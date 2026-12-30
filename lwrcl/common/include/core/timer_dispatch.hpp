#pragma once

#include <chrono>
#include <cstdio>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <utility>

#ifdef LWRCL_ZENOH_PICO
#include "core/single_thread_timer.hpp"
#else
#include "core/callback_group.hpp"
#include "core/dds_callback_scope.hpp"

namespace lwrcl
{
  using TimerMutex = std::mutex;

  namespace detail
  {
    class TimerDispatch
    {
    protected:
      void lwrcl_set_callback_group(CallbackGroup::SharedPtr group) { group_ = std::move(group); }

      static void invalid_period() { throw std::invalid_argument("Timer period must be non-negative"); }

      // Claim the callback group before the period so a busy executor never loses a tick.
      bool acquire(const std::shared_ptr<TimerMutex> &mutex, std::unique_lock<TimerMutex> &lock) const
      {
        // A nested spin must leave a due tick available to the outer dispatch.
        if (mutex && DdsCallbackScope::holds(mutex.get())) return false;
        if (!filtered()) return true;
        return callback_may_run(group_.get()) &&
               (!dispatch_context().try_lock || acquire_callback(group_.get(), mutex, lock));
      }

      std::chrono::nanoseconds dispatch_delay(const std::shared_ptr<TimerMutex> &mutex) const
      {
        if (!filtered()) return std::chrono::nanoseconds::zero();
        if (!callback_may_run(group_.get())) return std::chrono::nanoseconds::max();
        // Recheck a busy mutually exclusive group without spinning on a due timer.
        if (dispatch_context().try_lock && mutex && !DdsCallbackScope::holds(mutex.get()))
        {
          if (!mutex->try_lock()) return std::chrono::milliseconds(1);
          mutex->unlock();
        }
        return std::chrono::nanoseconds::zero();
      }

      static void invoke(const std::function<void()> &callback)
      {
        try { callback(); }
        catch (const std::exception &e) { std::fprintf(stderr, "Exception in timer callback: %s\n", e.what()); }
        catch (...) { std::fprintf(stderr, "Unknown exception in timer callback.\n"); }
      }

    private:
      bool filtered() const { return group_ || dispatch_filters().load(std::memory_order_relaxed) != 0; }
      CallbackGroup::SharedPtr group_;
    };
  } // namespace detail
} // namespace lwrcl
#endif
