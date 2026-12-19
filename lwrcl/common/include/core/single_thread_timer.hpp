#pragma once

#include <chrono>
#include <functional>
#include <memory>
#include <mutex>

namespace lwrcl
{
  // Pico executes timers and callbacks on the application thread without exceptions.
  struct TimerMutex
  {
    void lock() {}
    void unlock() {}
  };

  namespace detail
  {
    class TimerDispatch
    {
    protected:
      template <typename Group>
      void lwrcl_set_callback_group(const Group &) {}
      static void invalid_period() {}  // TimerBase cancels the invalid timer.
      static bool acquire(const std::shared_ptr<TimerMutex> &, std::unique_lock<TimerMutex> &) { return true; }
      static std::chrono::nanoseconds dispatch_delay(const std::shared_ptr<TimerMutex> &)
      {
        return std::chrono::nanoseconds::zero();
      }
      static void invoke(const std::function<void()> &callback) { callback(); }
    };
  } // namespace detail
} // namespace lwrcl
