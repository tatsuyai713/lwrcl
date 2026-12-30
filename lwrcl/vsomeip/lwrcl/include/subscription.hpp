#ifndef LWRCL_SUBSCRIBER_HPP_
#define LWRCL_SUBSCRIBER_HPP_

#include "core/message_queue.hpp"
#include "core/polling_wait_set.hpp"
#include <type_traits>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <vsomeip/vsomeip.hpp>
#include "qos.hpp"
#include "serialized_message.hpp"
#include "vsomeip_header.hpp"

#define MAX_POLLABLE_BUFFER_SIZE 100

namespace lwrcl
{
  bool ok(void);

  template <typename T>
  class Serialization;

  template <typename T>
  class LoanedSubscriptionMessage
  {
  public:
    struct SampleInfo
    {
      bool valid_data = false;
    };

    LoanedSubscriptionMessage() = default;

    explicit LoanedSubscriptionMessage(std::shared_ptr<T> shared_message)
        : shared_message_(std::move(shared_message)),
          is_valid_(shared_message_ != nullptr)
    {
    }

    ~LoanedSubscriptionMessage() = default;

    LoanedSubscriptionMessage(const LoanedSubscriptionMessage &) = delete;
    LoanedSubscriptionMessage &operator=(const LoanedSubscriptionMessage &) = delete;

    LoanedSubscriptionMessage(LoanedSubscriptionMessage &&other) noexcept
        : shared_message_(std::move(other.shared_message_)),
          is_valid_(other.is_valid_)
    {
      other.is_valid_ = false;
    }

    LoanedSubscriptionMessage &operator=(LoanedSubscriptionMessage &&other) noexcept
    {
      if (this != &other)
      {
        shared_message_ = std::move(other.shared_message_);
        is_valid_ = other.is_valid_;
        other.is_valid_ = false;
      }
      return *this;
    }

    bool is_valid() const { return is_valid_ && shared_message_ != nullptr; }
    explicit operator bool() const { return is_valid(); }

    T &get()
    {
      if (!is_valid()) throw std::runtime_error("Attempting to access invalid loaned message");
      return *shared_message_;
    }

    const T &get() const
    {
      if (!is_valid()) throw std::runtime_error("Attempting to access invalid loaned message");
      return *shared_message_;
    }

    T *operator->() { return &get(); }
    const T *operator->() const { return &get(); }
    T &operator*() { return get(); }
    const T &operator*() const { return get(); }

    SampleInfo get_sample_info() const
    {
      if (!is_valid()) throw std::runtime_error("Attempting to access sample info of invalid loaned message");
      return SampleInfo{true};
    }

    void release()
    {
      shared_message_.reset();
      is_valid_ = false;
    }

  private:
    std::shared_ptr<T> shared_message_;
    bool is_valid_ = false;
  };

  namespace someip_detail
  {
    struct WaitSignal
    {
      std::mutex mutex;
      std::condition_variable cv;
    };

    // One registration per holder. A queue never owns a waiting executor.
    struct Watch
    {
      std::shared_ptr<WaitSignal> signal;
    };
  }

  struct SubscriptionHolder
  {
    const void *id = nullptr;
    std::function<bool()> has_message;
    std::function<bool(void *, MessageInfo &)> take;
  };

  inline size_t pollable_buffer_bound(const QoS &qos)
  {
    if (qos.get_history() == QoS::HistoryPolicy::KEEP_ALL || qos.get_depth() == 0)
    {
      return MAX_POLLABLE_BUFFER_SIZE;
    }
    return qos.get_depth();
  }

  template <typename T>
  class SubscriberWaitSet
  {
  public:
    SubscriberWaitSet(
        std::function<void(std::shared_ptr<T>)> callback_function,
        std::shared_ptr<std::mutex> node_mutex,
        size_t buffer_bound = MAX_POLLABLE_BUFFER_SIZE)
        : callback_function_(std::move(callback_function)),
          node_mutex_(std::move(node_mutex)),
          stop_flag_(false),
          pollable_buffer_(),
          buffer_bound_(buffer_bound > 0 ? buffer_bound : 1),
          count_(0)
    {
    }

    ~SubscriberWaitSet() { stop(); }

    SubscriberWaitSet(const SubscriberWaitSet &) = delete;
    SubscriberWaitSet &operator=(const SubscriberWaitSet &) = delete;
    SubscriberWaitSet(SubscriberWaitSet &&) = delete;
    SubscriberWaitSet &operator=(SubscriberWaitSet &&) = delete;

    void watch(const std::shared_ptr<someip_detail::Watch> &watcher)
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      watchers_.erase(std::remove_if(watchers_.begin(), watchers_.end(),
        [](const auto &weak) { return weak.expired(); }), watchers_.end());
      watchers_.push_back(watcher);
    }

    void on_message_received(std::shared_ptr<T> message)
    {
      if (stop_flag_.load(std::memory_order_acquire) || !message) return;

      lwrcl::MessageInfo info;
      info.source_timestamp = std::chrono::system_clock::now();
      std::shared_ptr<T> dropped;
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        const bool was_empty = pollable_buffer_.empty();
        auto queued = callback_function_ ? message : std::move(message);
        dropped = pollable_buffer_.push(std::move(queued), info, buffer_bound_);
        buffered_.store(pollable_buffer_.size(), std::memory_order_release);
        // Pair with the last readiness check before sleeping. has_message()
        // reads only the atomic count, so it never takes the queue lock.
        if (was_empty)
          for (const auto &weak : watchers_)
            if (auto watcher = weak.lock())
            {
              auto &signal = *watcher->signal;
              { std::lock_guard<std::mutex> sync(signal.mutex); }
              signal.cv.notify_all();
            }
      }

      if (callback_function_)
      {
        std::unique_lock<std::mutex> lock;
        if (node_mutex_) lock = std::unique_lock<std::mutex>(*node_mutex_);
        try
        {
          callback_function_(message);
        }
        catch (const std::exception &e)
        {
          std::cerr << "Exception in subscription callback: " << e.what() << std::endl;
        }
        catch (...)
        {
          std::cerr << "Unknown exception in subscription callback." << std::endl;
        }
      }

      // The callback already ran on the vsomeip dispatcher thread; waking
      // Node::spin() (which only services timers here) would just cost a
      // context switch per message.
    }

    void ready(std::shared_ptr<vsomeip::application> /*app*/)
    {
      stop_flag_.store(false, std::memory_order_release);
    }

    void start() {}
    void stop() { stop_flag_.store(true, std::memory_order_release); }

    void add_to_waitset(
        std::shared_ptr<std::condition_variable> cv,
        std::shared_ptr<std::mutex> cv_mutex,
        std::shared_ptr<std::atomic<bool>> pending)
    {
      std::lock_guard<std::mutex> lock(waitset_link_mutex_);
      node_cv_ = std::move(cv);
      node_cv_mutex_ = std::move(cv_mutex);
      node_data_pending_ = std::move(pending);
    }

    bool invoke_if_data() { return false; }

    int32_t get_publisher_count() const { return count_.load(std::memory_order_relaxed); }
    void set_publisher_count(int32_t count) { count_.store(count, std::memory_order_relaxed); }

    bool take(std::shared_ptr<T> &out_msg, lwrcl::MessageInfo &info)
    {
      if (!has_message()) return false;
      std::unique_lock<std::mutex> lock(queue_mutex_);
      if (pollable_buffer_.empty()) return false;
      auto front = pollable_buffer_.pop(info);
      buffered_.store(pollable_buffer_.size(), std::memory_order_release);
      lock.unlock();
      out_msg = std::move(front);
      return true;
    }

    bool take(T &out_msg, lwrcl::MessageInfo &info)
    {
      std::shared_ptr<T> msg_ptr;
      if (!take(msg_ptr, info) || !msg_ptr) return false;
      // A callback may retain its sample after take() returns.
      if constexpr (std::is_nothrow_move_assignable_v<T>)
      {
        if (!callback_function_ && msg_ptr.use_count() == 1)
        {
          out_msg = std::move(*msg_ptr);
          return true;
        }
      }
      out_msg = *msg_ptr;
      return true;
    }

    bool take_loaned(LoanedSubscriptionMessage<T> &out_loaned)
    {
      lwrcl::MessageInfo info;
      std::shared_ptr<T> msg_ptr;
      if (!take(msg_ptr, info)) return false;
      out_loaned = LoanedSubscriptionMessage<T>(std::move(msg_ptr));
      return out_loaned.is_valid();
    }

    bool has_message() const { return buffered_count() != 0; }
    size_t buffered_count() const { return buffered_.load(std::memory_order_acquire); }

  private:
    std::function<void(std::shared_ptr<T>)> callback_function_;
    std::shared_ptr<std::mutex> node_mutex_;
    std::mutex waitset_link_mutex_;
    std::shared_ptr<std::condition_variable> node_cv_;
    std::shared_ptr<std::mutex> node_cv_mutex_;
    std::shared_ptr<std::atomic<bool>> node_data_pending_;
    std::atomic<bool> stop_flag_;
    std::mutex queue_mutex_;
    core::MessageQueue<T> pollable_buffer_;
    std::vector<std::weak_ptr<someip_detail::Watch>> watchers_;
    std::atomic<size_t> buffered_{0};
    size_t buffer_bound_;
    std::atomic<int32_t> count_{0};
  };

  class ISubscription
  {
  public:

    using SharedPtr = std::shared_ptr<ISubscription>;
    virtual ~ISubscription() = default;
    virtual void stop() = 0;
    virtual void add_to_waitset(
        std::shared_ptr<std::condition_variable> cv,
        std::shared_ptr<std::mutex> cv_mutex,
        std::shared_ptr<std::atomic<bool>> pending) = 0;
    virtual bool invoke_if_data() = 0;

  protected:
    ISubscription() = default;
  };

  template <typename T>
  class Subscription : public ISubscription, public std::enable_shared_from_this<Subscription<T>>
  {
  public:
    using SharedPtr = std::shared_ptr<Subscription<T>>;

    Subscription(
        std::shared_ptr<vsomeip::application> app,
        const std::string &topic_name,
        const QoS &qos,
        std::function<void(std::shared_ptr<T>)> callback_function,
        std::shared_ptr<std::mutex> node_mutex)
        : app_(std::move(app)),
          waitset_(std::move(callback_function), std::move(node_mutex), pollable_buffer_bound(qos)),
          topic_name_(topic_name),
          service_id_(someip_id::topic_to_service_id(topic_name)),
          instance_id_(someip_id::default_instance_id()),
          event_id_(someip_id::default_event_id()),
          eventgroup_id_(someip_id::default_eventgroup_id()),
          state_(std::make_shared<CallbackState>())
    {
      if (!app_)
      {
        throw std::invalid_argument("vsomeip application pointer must not be null");
      }
      try
      {
        waitset_.ready(app_);

        auto st = state_;
        // Register handlers BEFORE requesting/subscribing so early availability/events are never missed.
        app_->register_message_handler(
            service_id_, instance_id_, event_id_,
            [this, st](const std::shared_ptr<vsomeip::message> &msg) {
              std::lock_guard<std::mutex> guard(st->cb_mutex);
              if (!st->alive.load(std::memory_order_acquire)) return;
              handle_message(msg);
            });

        app_->register_availability_handler(
            service_id_, instance_id_,
            [this, st](vsomeip::service_t, vsomeip::instance_t, bool is_available) {
              std::lock_guard<std::mutex> guard(st->cb_mutex);
              if (!st->alive.load(std::memory_order_acquire)) return;
              waitset_.set_publisher_count(is_available ? 1 : 0);
            });

        app_->request_service(service_id_, instance_id_);

        std::set<vsomeip::eventgroup_t> eventgroups;
        eventgroups.insert(eventgroup_id_);
        app_->request_event(
            service_id_, instance_id_, event_id_, eventgroups,
            qos.get_durability() == QoS::DurabilityPolicy::TRANSIENT_LOCAL
                ? vsomeip::event_type_e::ET_FIELD : vsomeip::event_type_e::ET_EVENT);

        app_->subscribe(service_id_, instance_id_, eventgroup_id_);
        waitset_.start();
      }
      catch (const std::exception &e)
      {
        cleanup();
        throw std::runtime_error("Failed to create vsomeip subscription: " + std::string(e.what()));
      }
    }

    ~Subscription() override
    {
      cleanup();
    }

    Subscription(const Subscription &) = delete;
    Subscription &operator=(const Subscription &) = delete;
    Subscription(Subscription &&) = delete;
    Subscription &operator=(Subscription &&) = delete;

    int32_t get_publisher_count() const { return waitset_.get_publisher_count(); }

    void stop() override { cleanup(); }

    void add_to_waitset(
        std::shared_ptr<std::condition_variable> cv,
        std::shared_ptr<std::mutex> cv_mutex,
        std::shared_ptr<std::atomic<bool>> pending) override
    {
      waitset_.add_to_waitset(std::move(cv), std::move(cv_mutex), std::move(pending));
    }

    bool invoke_if_data() override { return waitset_.invoke_if_data(); }

    bool take(std::shared_ptr<T> &out_msg, lwrcl::MessageInfo &info) { return waitset_.take(out_msg, info); }
    bool take(T &out_msg, lwrcl::MessageInfo &info) { return waitset_.take(out_msg, info); }
    bool take(std::shared_ptr<T> &out_msg) { lwrcl::MessageInfo info; return waitset_.take(out_msg, info); }
    bool take(T &out_msg) { lwrcl::MessageInfo info; return waitset_.take(out_msg, info); }

    void watch(const std::shared_ptr<someip_detail::Watch> &watcher) { waitset_.watch(watcher); }
    bool has_message() const { return waitset_.has_message(); }
    bool has_data() const { return has_message(); }
    bool take_loaned_message(LoanedSubscriptionMessage<T> &out_loaned) { return waitset_.take_loaned(out_loaned); }
    bool can_loan_messages() const { return false; }
    size_t get_message_count() const { return waitset_.buffered_count(); }
    std::string get_topic_name() const { return topic_name_; }

  private:
    struct CallbackState
    {
      std::mutex cb_mutex;
      std::atomic<bool> alive{true};
    };

    void handle_message(const std::shared_ptr<vsomeip::message> &vsomeip_msg)
    {
      if (!vsomeip_msg) return;

      auto payload = vsomeip_msg->get_payload();
      if (!payload) return;
      const vsomeip::byte_t *data = payload->get_data();
      vsomeip::length_t len = payload->get_length();
      if (data == nullptr || len < 4) return;

      try
      {
        auto msg = std::make_shared<T>();
        Serialization<T>::deserialize_from_buffer(data, len, msg.get());
        waitset_.on_message_received(std::move(msg));
      }
      catch (const std::exception &e)
      {
        std::cerr << "vsomeip CDR deserialization error on topic '" << topic_name_
                  << "': " << e.what() << std::endl;
      }
      catch (...)
      {
        std::cerr << "vsomeip unknown CDR deserialization error on topic '" << topic_name_
                  << "'" << std::endl;
      }
    }

    void cleanup()
    {
      // Unregister first, then acquire cb_mutex so any in-flight callback finishes before destruction.
      if (app_)
      {
        app_->unregister_message_handler(service_id_, instance_id_, event_id_);
        app_->unregister_availability_handler(service_id_, instance_id_);
        app_->unsubscribe(service_id_, instance_id_, eventgroup_id_);
        app_->release_event(service_id_, instance_id_, event_id_);
        app_->release_service(service_id_, instance_id_);
      }
      {
        std::lock_guard<std::mutex> guard(state_->cb_mutex);
        state_->alive.store(false, std::memory_order_release);
      }
      waitset_.stop();
    }

    std::shared_ptr<vsomeip::application> app_;
    SubscriberWaitSet<T> waitset_;
    std::string topic_name_;
    vsomeip::service_t service_id_;
    vsomeip::instance_t instance_id_;
    vsomeip::event_t event_id_;
    vsomeip::eventgroup_t eventgroup_id_;
    std::shared_ptr<CallbackState> state_;
  };

  class WaitSet
  {
  public:
    WaitSet() = default;

    template <typename T>
    WaitSet(std::initializer_list<std::shared_ptr<Subscription<T>>> init_list)
    {
      for (const auto &sub : init_list) add_subscription<T>(sub);
    }

    template <typename T>
    void add_subscription(std::shared_ptr<Subscription<T>> sub)
    {
      if (!sub) throw std::invalid_argument("Cannot add null subscription to WaitSet");
      SubscriptionHolder holder;
      holder.id = sub.get();
      if (!signal_) signal_ = std::make_shared<someip_detail::WaitSignal>();
      auto watcher = std::make_shared<someip_detail::Watch>();
      watcher->signal = signal_;
      sub->watch(watcher);
      holder.has_message = [sub, watcher]() -> bool { return sub->has_message(); };
      holder.take = [sub](void *data_ptr, MessageInfo &info) -> bool {
        T *typed_ptr = static_cast<T *>(data_ptr);
        return sub->take(*typed_ptr, info);
      };
      subs_.push_back(std::move(holder));
    }

    template <typename T>
    void remove_subscription(const std::shared_ptr<Subscription<T>> &sub)
    {
      if (!sub) return;
      const void *target_id = sub.get();
      subs_.erase(
          std::remove_if(subs_.begin(), subs_.end(),
                         [target_id](const SubscriptionHolder &h) { return h.id == target_id; }),
          subs_.end());
    }

    WaitResult wait() { return wait_for(std::chrono::nanoseconds(-1)); }

    template <typename Rep, typename Period>
    WaitResult wait(std::chrono::duration<Rep, Period> timeout)
    {
      return wait_for(detail::spin_timeout(timeout));
    }

    template <typename Rep, typename Period>
    WaitResult wait_for(std::chrono::duration<Rep, Period> timeout)
    {
      return wait_for(detail::spin_timeout(timeout));
    }

    WaitResult wait_for(std::chrono::nanoseconds timeout)
    {
      return core::poll_subscriptions(subs_, timeout, ok, [this](std::chrono::nanoseconds slice) {
        std::unique_lock<std::mutex> lock(signal_->mutex);
        signal_->cv.wait_for(lock, slice, [this] {
          return std::any_of(subs_.begin(), subs_.end(),
                             [](const auto &entry) { return entry.has_message(); });
        });
      });
    }

    const std::vector<SubscriptionHolder> &get_subscriptions() const { return subs_; }

  private:
    std::shared_ptr<someip_detail::WaitSignal> signal_;
    std::vector<SubscriptionHolder> subs_;
  };
} // namespace lwrcl

#endif // LWRCL_SUBSCRIBER_HPP_
