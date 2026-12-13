#pragma once

#include <algorithm>
#include <memory>
#include <thread>
#include <vector>
#include "core/subscription_types.hpp"

namespace lwrcl::core
{
  template <template<class> class Subscription, class SubscriptionHolder, bool (*ok)()>
  class PollingWaitSet
  {
  public:
    PollingWaitSet() = default;

    template <typename T>
    PollingWaitSet(std::initializer_list<std::shared_ptr<Subscription<T>>> init_list)
    {
      for (const auto &sub : init_list)
      {
        add_subscription<T>(sub);
      }
    }

    template <typename T>
    void add_subscription(std::shared_ptr<Subscription<T>> sub)
    {
      if (!sub)
      {
        throw std::invalid_argument("Cannot add null subscription to WaitSet");
      }
      SubscriptionHolder holder;
      holder.id = sub.get();
      holder.has_message = [sub]() -> bool
      { return sub->has_message(); };
      holder.take = [sub](void *data_ptr, MessageInfo &info) -> bool
      {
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
      auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(timeout);
      return wait_for(ns);
    }

    WaitResult wait_for(std::chrono::nanoseconds timeout)
    {
      auto start = std::chrono::steady_clock::now();
      while (true)
      {
        for (auto &holder : subs_)
        {
          if (holder.has_message())
          {
            return WaitResult(WaitResultKind::Ready);
          }
        }

        if (!ok())
        {
          return WaitResult(WaitResultKind::Error);
        }

        if (timeout.count() >= 0)
        {
          auto now = std::chrono::steady_clock::now();
          if (now - start >= timeout)
          {
            return WaitResult(WaitResultKind::Timeout);
          }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }

    const std::vector<SubscriptionHolder> &get_subscriptions() const { return subs_; }

  private:
    std::vector<SubscriptionHolder> subs_;
  };
} // namespace lwrcl::core
