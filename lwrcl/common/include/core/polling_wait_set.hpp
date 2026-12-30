#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>
#include "core/future.hpp"
#include "core/subscription_types.hpp"

namespace lwrcl::core
{
  // For backends whose wait sets own a stable list of subscriptions.
  // Preserve their strong references and avoid reading the clock on polls.
  struct PollSleep
  {
    void operator()(std::chrono::nanoseconds slice) const { std::this_thread::sleep_for(slice); }
  };

  template<class Holders, class Running, class Sleep = PollSleep>
  WaitResult poll_subscriptions(const Holders &holders, std::chrono::nanoseconds timeout,
                                Running running, Sleep sleep = {})
  {
    using Clock = std::chrono::steady_clock;
    using Nanoseconds = std::chrono::nanoseconds;
    if (holders.empty()) return WaitResult(WaitResultKind::Empty);
    const auto start = timeout.count() > 0 ? Clock::now() : Clock::time_point{};
    for (;;)
    {
      for (const auto &holder : holders)
        if (holder.has_message()) return WaitResult(WaitResultKind::Ready);
      if (!running()) return WaitResult(WaitResultKind::Error);
      if (timeout.count() == 0) return WaitResult(WaitResultKind::Timeout);
      Nanoseconds slice = std::chrono::milliseconds(1);
      if (timeout.count() > 0)
      {
        const auto elapsed = std::chrono::duration_cast<Nanoseconds>(Clock::now() - start);
        if (elapsed >= timeout) return WaitResult(WaitResultKind::Timeout);
        slice = std::min(slice, timeout - elapsed);
      }
      sleep(slice);
    }
  }

  template <template<class> class Subscription, class SubscriptionHolder, bool (*ok)()>
  class PollingWaitSet
  {
  public:
    // Type erasure at the entry level also accepts WaitSet({{sub_a}, {sub_b}})
    // when the two subscriptions have different message types.
    struct SubscriptionEntry
    {
      template <typename T>
      SubscriptionEntry(const std::shared_ptr<Subscription<T>> &sub) : alive(sub)
      {
        if (!sub) throw std::invalid_argument("subscription is nullptr");
        std::weak_ptr<Subscription<T>> weak = sub;
        holder.id = sub.get();
        holder.has_message = [weak] {
          auto reader = weak.lock();
          return reader && reader->has_message();
        };
        holder.take = [weak](void *data, MessageInfo &info) {
          if (!data) throw std::invalid_argument("message is nullptr");
          auto reader = weak.lock();
          return reader && reader->take(*static_cast<T *>(data), info);
        };
      }
      std::weak_ptr<void> alive;
      SubscriptionHolder holder;
    };

    PollingWaitSet() = default;
    PollingWaitSet(std::initializer_list<SubscriptionEntry> subscriptions)
    {
      for (const auto &entry : subscriptions) add_entry(entry);
    }

    template <typename T>
    void add_subscription(const std::shared_ptr<Subscription<T>> &sub)
    {
      add_entry(SubscriptionEntry(sub));
    }

    template <typename T>
    void remove_subscription(const std::shared_ptr<Subscription<T>> &sub)
    {
      if (!sub) throw std::invalid_argument("subscription is nullptr");
      std::lock_guard<std::mutex> lock(mutex_);
      auto &entries = writable_entries();
      auto it = std::find_if(entries.begin(), entries.end(), [&](const auto &entry) {
        return entry->holder.id == sub.get() && !entry->alive.expired();
      });
      if (it == entries.end()) throw std::runtime_error("subscription not in wait set");
      (*it)->active = false;
      entries.erase(it);
    }

    void prune_deleted_entities()
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto &entries = writable_entries();
      entries.erase(std::remove_if(entries.begin(), entries.end(), [](const auto &entry) {
        return entry->alive.expired();
      }), entries.end());
    }

    size_t size_of_subscriptions() const { return snapshot()->size(); }

    WaitResult wait() { return wait_for(std::chrono::nanoseconds(-1)); }

    template <typename Rep, typename Period>
    WaitResult wait(std::chrono::duration<Rep, Period> timeout)
    {
      return wait_for(::lwrcl::detail::spin_timeout(timeout));
    }

    template <typename Rep, typename Period>
    WaitResult wait_for(std::chrono::duration<Rep, Period> timeout)
    {
      return wait(timeout);
    }

    WaitResult wait_for(std::chrono::nanoseconds timeout)
    {
      using Clock = std::chrono::steady_clock;
      // Neither a nonblocking poll nor an unlimited wait needs a timestamp.
      const auto start = timeout.count() > 0 ? Clock::now() : Clock::time_point{};
      while (true)
      {
        // A has_message() implementation may unregister a reader. Never call
        // it with the registry locked, or use iterators into a mutated list.
        const auto generation = generation_.load(std::memory_order_acquire);
        const auto entries = snapshot();
        bool live = false;
        for (const auto &entry : *entries)
        {
          if (!entry->active.load(std::memory_order_acquire)) continue;
          const bool ready = entry->holder.has_message();
          if (!entry->active || entry->alive.expired()) continue;
          live = true;
          if (ready) return WaitResult(WaitResultKind::Ready);
        }
        const bool changed = generation_.load(std::memory_order_acquire) != generation;
        if (changed)
        {
          const auto current = snapshot();
          live = std::any_of(current->begin(), current->end(), [](const auto &entry) {
            return entry->active && !entry->alive.expired();
          });
        }
        if (!live) return WaitResult(WaitResultKind::Empty);
        if (!ok()) return WaitResult(WaitResultKind::Error);

        if (timeout.count() == 0) return WaitResult(WaitResultKind::Timeout);
        auto slice = std::chrono::nanoseconds(std::chrono::milliseconds(1));
        if (timeout.count() >= 0)
        {
          const auto elapsed = Clock::now() - start;
          if (elapsed >= timeout) return WaitResult(WaitResultKind::Timeout);
          slice = std::min<std::chrono::nanoseconds>(slice, timeout - elapsed);
        }
        if (!changed) std::this_thread::sleep_for(slice);
      }
    }

    std::vector<SubscriptionHolder> get_subscriptions() const
    {
      const auto entries = snapshot();
      std::vector<SubscriptionHolder> holders;
      holders.reserve(entries->size());
      for (const auto &entry : *entries) holders.push_back(entry->holder);
      return holders;
    }

  private:
    struct Registration : SubscriptionEntry
    {
      explicit Registration(SubscriptionEntry entry) : SubscriptionEntry(std::move(entry)) {}
      std::atomic<bool> active{true};
    };
    using Entries = std::vector<std::shared_ptr<Registration>>;

    std::shared_ptr<const Entries> snapshot() const
    {
      std::lock_guard<std::mutex> lock(mutex_);
      published_ = true;
      return entries_;
    }

    // A released reader does not synchronize with shared_ptr::use_count().
    // Leave published snapshots immutable and batch subsequent edits.
    Entries &writable_entries()
    {
      if (published_)
      {
        entries_ = std::make_shared<Entries>(*entries_);
        published_ = false;
        generation_.fetch_add(1, std::memory_order_release);
      }
      return *entries_;
    }

    void add_entry(SubscriptionEntry entry)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto &existing : *entries_)
        if (existing->holder.id == entry.holder.id && !existing->alive.expired())
          throw std::runtime_error("subscription already in wait set");
      writable_entries().push_back(std::make_shared<Registration>(std::move(entry)));
    }

    // A polling pass only reacquires the lock when its snapshot was replaced.
    std::atomic<uint64_t> generation_{0};
    mutable std::mutex mutex_;
    mutable bool published_ = false;
    std::shared_ptr<Entries> entries_ = std::make_shared<Entries>();
  };
} // namespace lwrcl::core
