#pragma once

// rclcpp::GuardCondition and rclcpp::WaitSet (WaitSetTemplate: WaitSet, ThreadSafeWaitSet,
// StaticWaitSet) for the Zenoh and Native backends. Included by rclcpp/rclcpp.hpp after the
// backend's lwrcl.hpp.
//
// Readiness: a subscription is ready when it holds a message to take() (checked every 1 ms while
// waiting; LWRCL subscriptions keep a copy for take() once they are in a wait set), a timer when
// it is due, a guard condition when it was triggered (wakes the wait at once), a waitable when its
// is_ready() says so. Clients and services are accepted but never reported ready: LWRCL delivers
// service requests and client responses on its own threads (see Client / Service).

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

#include "core/subscription_types.hpp"
#include "timer.hpp"

namespace lwrcl
{
  bool ok(void);

  namespace detail
  {
    // Wakes every waiting wait set (guard condition triggers).
    struct WaitSetSignal
    {
      std::mutex mutex;
      std::condition_variable cv;
      uint64_t generation = 0;
      static WaitSetSignal &instance()
      {
        static WaitSetSignal *const signal = new WaitSetSignal();  // never destroyed
        return *signal;
      }
      void notify()
      {
        {
          std::lock_guard<std::mutex> lock(mutex);
          ++generation;
        }
        cv.notify_all();
      }
    };
  } // namespace detail

  // rclcpp::GuardCondition.
  class GuardCondition
  {
  public:
    using SharedPtr = std::shared_ptr<GuardCondition>;
    using WeakPtr = std::weak_ptr<GuardCondition>;
    using UniquePtr = std::unique_ptr<GuardCondition>;

    GuardCondition() = default;
    // rclcpp's (context, options) form: both are accepted and not used.
    template <typename ContextT, typename... Options>
    explicit GuardCondition(const ContextT &, const Options &...) {}
    virtual ~GuardCondition() = default;

    GuardCondition(const GuardCondition &) = delete;
    GuardCondition &operator=(const GuardCondition &) = delete;

    // Wakes the wait sets that contain this guard condition, or, when an on-trigger callback is
    // set, calls it with 1 instead.
    void trigger()
    {
      std::function<void(size_t)> callback;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (on_trigger_callback_)
        {
          callback = on_trigger_callback_;
        }
        else
        {
          ++unread_count_;
          triggered_.store(true, std::memory_order_release);
        }
      }
      if (callback)
      {
        callback(1);
        return;
      }
      detail::WaitSetSignal::instance().notify();
    }
    bool exchange_in_use_by_wait_set_state(bool in_use_state) { return in_use_by_wait_set_.exchange(in_use_state); }
    // As rclcpp: triggers that happened before are reported to the new callback at once.
    void set_on_trigger_callback(std::function<void(size_t)> callback)
    {
      size_t unread = 0;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        on_trigger_callback_ = callback;
        if (callback && unread_count_ > 0)
        {
          unread = unread_count_;
          unread_count_ = 0;
          triggered_.store(false, std::memory_order_release);
        }
      }
      if (callback && unread > 0) callback(unread);
    }

    // LWRCL internals for WaitSetTemplate.
    bool lwrcl_triggered() const { return triggered_.load(std::memory_order_acquire); }
    void lwrcl_clear()
    {
      std::lock_guard<std::mutex> lock(mutex_);
      triggered_.store(false, std::memory_order_release);
      unread_count_ = 0;
    }

  private:
    std::mutex mutex_;
    std::function<void(size_t)> on_trigger_callback_;
    size_t unread_count_ = 0;
    std::atomic<bool> triggered_{false};
    std::atomic<bool> in_use_by_wait_set_{false};
  };

  // rclcpp::Waitable: LWRCL waits on is_ready() only (no rcl wait set). take_data()/execute() are
  // called by the user after a wait, as with rclcpp wait sets.
  class Waitable
  {
  public:
    using SharedPtr = std::shared_ptr<Waitable>;
    virtual ~Waitable() = default;
    virtual bool is_ready() { return false; }
    virtual std::shared_ptr<void> take_data() { return nullptr; }
    virtual void execute(const std::shared_ptr<void> & /*data*/) {}
    bool exchange_in_use_by_wait_set_state(bool in_use_state) { return in_use_.exchange(in_use_state); }

  private:
    std::atomic<bool> in_use_{false};
  };

  // rclcpp::SubscriptionWaitSetMask: accepted (LWRCL waits on messages only).
  struct SubscriptionWaitSetMask
  {
    bool include_subscription = true;
    bool include_events = true;
    bool include_intra_process_waitable = true;
  };

  namespace detail
  {
    template <class S, class = void>
    struct has_has_message : std::false_type
    {
    };
    template <class S>
    struct has_has_message<S, std::void_t<decltype(std::declval<S &>().has_message())>> : std::true_type
    {
    };
    template <class S, class = void>
    struct has_enable_poll_buffer : std::false_type
    {
    };
    template <class S>
    struct has_enable_poll_buffer<S, std::void_t<decltype(std::declval<S &>().enable_poll_buffer())>> : std::true_type
    {
    };

    // Type-erased wait set entry: identity, liveness and readiness.
    struct WaitEntry
    {
      const void *id = nullptr;
      std::weak_ptr<void> alive;
      std::function<bool()> ready;  // nullptr: never ready
    };

    template <class S>
    WaitEntry subscription_entry(const std::shared_ptr<S> &sub)
    {
      if (!sub) throw std::invalid_argument("subscription is nullptr");
      WaitEntry entry;
      entry.id = sub.get();
      entry.alive = std::static_pointer_cast<void>(std::const_pointer_cast<std::remove_const_t<S>>(sub));
      if constexpr (has_enable_poll_buffer<S>::value) sub->enable_poll_buffer();
      if constexpr (has_has_message<S>::value)
      {
        std::weak_ptr<S> weak = sub;
        entry.ready = [weak]() {
          auto locked = weak.lock();
          return locked && locked->has_message();
        };
      }
      else
      {
        static_assert(has_has_message<S>::value,
                      "LWRCL WaitSet: pass the typed subscription (rclcpp::Subscription<T>::SharedPtr)");
      }
      return entry;
    }

    inline void add_entry(std::vector<WaitEntry> &entries, WaitEntry entry, const char *what)
    {
      for (const auto &e : entries)
      {
        if (e.id == entry.id && !e.alive.expired())
          throw std::runtime_error(std::string(what) + " already associated with a wait set");
      }
      entries.push_back(std::move(entry));
    }
    inline void remove_entry(std::vector<WaitEntry> &entries, const void *id, const char *what)
    {
      auto it = std::find_if(entries.begin(), entries.end(), [&](const WaitEntry &e) { return e.id == id; });
      if (it == entries.end()) throw std::runtime_error(std::string(what) + " not in wait set");
      entries.erase(it);
    }
    inline void prune(std::vector<WaitEntry> &entries)
    {
      entries.erase(std::remove_if(entries.begin(), entries.end(), [](const WaitEntry &e) { return e.alive.expired(); }),
                    entries.end());
    }

    struct NoLock
    {
      void lock() {}
      void unlock() {}
    };
  } // namespace detail

  template <class WaitSetT>
  class WaitResultTemplate;

  // rclcpp::WaitSetTemplate. ThreadSafe = true: add/remove/wait may be called from several
  // threads (rclcpp::ThreadSafeWaitSet).
  template <bool ThreadSafe>
  class WaitSetTemplate
  {
  public:
    using SharedPtr = std::shared_ptr<WaitSetTemplate>;
    using UniquePtr = std::unique_ptr<WaitSetTemplate>;

    // rclcpp's SubscriptionEntry etc.: an entity (plus mask) for the constructor lists.
    struct SubscriptionEntry
    {
      template <class S>
      SubscriptionEntry(std::shared_ptr<S> sub, const SubscriptionWaitSetMask &mask_in = {})
          : entry(detail::subscription_entry(sub)), mask(mask_in)
      {
      }
      detail::WaitEntry entry;
      SubscriptionWaitSetMask mask;
    };
    struct WaitableEntry
    {
      WaitableEntry(std::shared_ptr<Waitable> waitable_in, std::shared_ptr<void> associated_entity_in = nullptr)
          : waitable(std::move(waitable_in)), associated_entity(std::move(associated_entity_in))
      {
      }
      std::shared_ptr<Waitable> waitable;
      std::shared_ptr<void> associated_entity;
    };

    explicit WaitSetTemplate(const std::vector<SubscriptionEntry> &subscriptions = {},
                             const std::vector<std::shared_ptr<GuardCondition>> &guard_conditions = {},
                             const std::vector<std::shared_ptr<TimerBase>> &timers = {},
                             const std::vector<std::shared_ptr<void>> &clients = {},
                             const std::vector<std::shared_ptr<void>> &services = {},
                             const std::vector<WaitableEntry> &waitables = {})
    {
      for (const auto &s : subscriptions) detail::add_entry(subscriptions_, s.entry, "subscription");
      for (const auto &g : guard_conditions) add_guard_condition(g);
      for (const auto &t : timers) add_timer(t);
      for (const auto &c : clients) add_client(c);
      for (const auto &s : services) add_service(s);
      for (const auto &w : waitables) add_waitable(w.waitable, w.associated_entity);
    }

    WaitSetTemplate(const WaitSetTemplate &) = delete;
    WaitSetTemplate &operator=(const WaitSetTemplate &) = delete;

    template <class S>
    void add_subscription(std::shared_ptr<S> subscription, const SubscriptionWaitSetMask & = {})
    {
      auto entry = detail::subscription_entry(subscription);
      std::lock_guard<Mutex> lock(mutex_);
      detail::add_entry(subscriptions_, std::move(entry), "subscription");
    }
    template <class S>
    void remove_subscription(std::shared_ptr<S> subscription, const SubscriptionWaitSetMask & = {})
    {
      std::lock_guard<Mutex> lock(mutex_);
      detail::remove_entry(subscriptions_, subscription.get(), "subscription");
    }

    void add_guard_condition(std::shared_ptr<GuardCondition> guard_condition)
    {
      if (!guard_condition) throw std::invalid_argument("guard_condition is nullptr");
      std::lock_guard<Mutex> lock(mutex_);
      for (const auto &g : guard_conditions_)
      {
        if (g.lock() == guard_condition) throw std::runtime_error("guard condition already in use by another wait set");
      }
      guard_condition->exchange_in_use_by_wait_set_state(true);
      guard_conditions_.push_back(guard_condition);
    }
    void remove_guard_condition(std::shared_ptr<GuardCondition> guard_condition)
    {
      std::lock_guard<Mutex> lock(mutex_);
      auto it = std::find_if(guard_conditions_.begin(), guard_conditions_.end(),
                             [&](const std::weak_ptr<GuardCondition> &g) { return g.lock() == guard_condition; });
      if (it == guard_conditions_.end()) throw std::runtime_error("guard condition not in wait set");
      guard_conditions_.erase(it);
      if (guard_condition) guard_condition->exchange_in_use_by_wait_set_state(false);
    }

    void add_timer(std::shared_ptr<TimerBase> timer)
    {
      if (!timer) throw std::invalid_argument("timer is nullptr");
      detail::WaitEntry entry;
      entry.id = timer.get();
      entry.alive = timer;
      std::weak_ptr<TimerBase> weak = timer;
      entry.ready = [weak]() {
        auto locked = weak.lock();
        return locked && locked->is_ready();
      };
      std::lock_guard<Mutex> lock(mutex_);
      detail::add_entry(timers_, std::move(entry), "timer");
    }
    void remove_timer(std::shared_ptr<TimerBase> timer)
    {
      std::lock_guard<Mutex> lock(mutex_);
      detail::remove_entry(timers_, timer.get(), "timer");
    }

    // Accepted, never ready (see the top of this file).
    template <class C>
    void add_client(std::shared_ptr<C> client)
    {
      if (!client) throw std::invalid_argument("client is nullptr");
      std::lock_guard<Mutex> lock(mutex_);
      detail::add_entry(clients_, detail::WaitEntry{client.get(), client, nullptr}, "client");
    }
    template <class C>
    void remove_client(std::shared_ptr<C> client)
    {
      std::lock_guard<Mutex> lock(mutex_);
      detail::remove_entry(clients_, client.get(), "client");
    }
    template <class S>
    void add_service(std::shared_ptr<S> service)
    {
      if (!service) throw std::invalid_argument("service is nullptr");
      std::lock_guard<Mutex> lock(mutex_);
      detail::add_entry(services_, detail::WaitEntry{service.get(), service, nullptr}, "service");
    }
    template <class S>
    void remove_service(std::shared_ptr<S> service)
    {
      std::lock_guard<Mutex> lock(mutex_);
      detail::remove_entry(services_, service.get(), "service");
    }

    void add_waitable(std::shared_ptr<Waitable> waitable, std::shared_ptr<void> /*associated_entity*/ = nullptr)
    {
      if (!waitable) throw std::invalid_argument("waitable is nullptr");
      detail::WaitEntry entry;
      entry.id = waitable.get();
      entry.alive = waitable;
      std::weak_ptr<Waitable> weak = waitable;
      entry.ready = [weak]() {
        auto locked = weak.lock();
        return locked && locked->is_ready();
      };
      std::lock_guard<Mutex> lock(mutex_);
      detail::add_entry(waitables_, std::move(entry), "waitable");
    }
    void remove_waitable(std::shared_ptr<Waitable> waitable)
    {
      std::lock_guard<Mutex> lock(mutex_);
      detail::remove_entry(waitables_, waitable.get(), "waitable");
    }

    void prune_deleted_entities()
    {
      std::lock_guard<Mutex> lock(mutex_);
      detail::prune(subscriptions_);
      detail::prune(timers_);
      detail::prune(clients_);
      detail::prune(services_);
      detail::prune(waitables_);
      guard_conditions_.erase(std::remove_if(guard_conditions_.begin(), guard_conditions_.end(),
                                             [](const std::weak_ptr<GuardCondition> &g) { return g.expired(); }),
                              guard_conditions_.end());
    }

    // Waits until an entity is ready (Ready), the timeout runs out (Timeout; negative: no
    // limit) or the wait set holds nothing (Empty, at once). A triggered guard condition is reset
    // by the wait that reports it.
    template <class Rep = int64_t, class Period = std::milli>
    WaitResultTemplate<WaitSetTemplate> wait(std::chrono::duration<Rep, Period> time_to_wait = std::chrono::duration<Rep, Period>(-1))
    {
      using clock = std::chrono::steady_clock;
      const auto timeout = std::chrono::duration_cast<std::chrono::nanoseconds>(time_to_wait);
      const bool unlimited = timeout.count() < 0 || timeout > std::chrono::hours(24 * 365);
      const auto deadline = clock::now() + (unlimited ? std::chrono::nanoseconds(0) : timeout);
      auto &signal = detail::WaitSetSignal::instance();
      while (true)
      {
        uint64_t seen;
        {
          std::lock_guard<std::mutex> lock(signal.mutex);
          seen = signal.generation;
        }
        {
          std::lock_guard<Mutex> lock(mutex_);
          if (empty_locked()) return WaitResultTemplate<WaitSetTemplate>(WaitResultKind::Empty, nullptr);
          if (poll_locked()) return WaitResultTemplate<WaitSetTemplate>(WaitResultKind::Ready, this);
        }
        if (!lwrcl::ok()) return WaitResultTemplate<WaitSetTemplate>(WaitResultKind::Timeout, nullptr);
        auto slice = std::chrono::nanoseconds(std::chrono::milliseconds(1));
        if (!unlimited)
        {
          const auto now = clock::now();
          if (now >= deadline) return WaitResultTemplate<WaitSetTemplate>(WaitResultKind::Timeout, nullptr);
          slice = std::min<std::chrono::nanoseconds>(slice, deadline - now);
        }
        std::unique_lock<std::mutex> lock(signal.mutex);
        signal.cv.wait_for(lock, slice, [&] { return signal.generation != seen; });
      }
    }

    size_t size_of_subscriptions() const { return subscriptions_.size(); }
    size_t size_of_guard_conditions() const { return guard_conditions_.size(); }
    size_t size_of_timers() const { return timers_.size(); }
    size_t size_of_clients() const { return clients_.size(); }
    size_t size_of_services() const { return services_.size(); }
    size_t size_of_waitables() const { return waitables_.size(); }

  private:
    using Mutex = std::conditional_t<ThreadSafe, std::recursive_mutex, detail::NoLock>;

    bool empty_locked() const
    {
      return subscriptions_.empty() && guard_conditions_.empty() && timers_.empty() && clients_.empty() &&
             services_.empty() && waitables_.empty();
    }
    bool poll_locked()
    {
      bool ready = false;
      for (const auto &weak : guard_conditions_)
      {
        auto g = weak.lock();
        if (g && g->lwrcl_triggered())
        {
          g->lwrcl_clear();
          ready = true;
        }
      }
      if (ready) return true;
      for (auto *list : {&subscriptions_, &timers_, &waitables_})
      {
        for (const auto &e : *list)
        {
          if (e.ready && e.ready()) return true;
        }
      }
      return false;
    }

    Mutex mutex_;
    std::vector<detail::WaitEntry> subscriptions_;
    std::vector<std::weak_ptr<GuardCondition>> guard_conditions_;
    std::vector<detail::WaitEntry> timers_;
    std::vector<detail::WaitEntry> clients_;
    std::vector<detail::WaitEntry> services_;
    std::vector<detail::WaitEntry> waitables_;
  };

  // rclcpp::WaitResult<WaitSetT>.
  template <class WaitSetT>
  class WaitResultTemplate
  {
  public:
    WaitResultTemplate(WaitResultKind kind, WaitSetT *wait_set) : kind_(kind), wait_set_(wait_set) {}
    WaitResultKind kind() const { return kind_; }
    // Only for a Ready result (std::runtime_error otherwise), as rclcpp.
    WaitSetT &get_wait_set()
    {
      if (kind_ != WaitResultKind::Ready || !wait_set_) throw std::runtime_error("cannot access wait set when the result was not ready");
      return *wait_set_;
    }
    const WaitSetT &get_wait_set() const
    {
      if (kind_ != WaitResultKind::Ready || !wait_set_) throw std::runtime_error("cannot access wait set when the result was not ready");
      return *wait_set_;
    }

  private:
    WaitResultKind kind_;
    WaitSetT *wait_set_;
  };

  using DynamicWaitSet = WaitSetTemplate<false>;
  using ThreadSafeWaitSet = WaitSetTemplate<true>;
  // rclcpp::StaticWaitSet<...>: the entity counts are not enforced (add/remove also work).
  template <size_t NumberOfSubscriptions, size_t NumberOfGuardCondtions, size_t NumberOfTimers,
            size_t NumberOfClients, size_t NumberOfServices, size_t NumberOfWaitables>
  using StaticWaitSet = WaitSetTemplate<false>;
} // namespace lwrcl
