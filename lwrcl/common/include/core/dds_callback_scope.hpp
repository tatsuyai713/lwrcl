#pragma once

#include <chrono>
#include <mutex>
#include <thread>

namespace lwrcl
{
  namespace detail
  {
    // A callback holding the group mutex can itself be stopping this reader.
    // Keep cancellation observable, but don't pay a full millisecond for
    // brief contention. Back off to the previous polling interval on long holds.
    template<class Stopped>
    bool lock_dds_callback(std::unique_lock<std::mutex> &lock, Stopped stopped)
    {
      if (lock.try_lock()) return true;
      unsigned delay_us = 16;
      while (!stopped())
      {
        std::this_thread::sleep_for(std::chrono::microseconds(delay_us));
        if (lock.try_lock()) return true;
        delay_us = delay_us >= 500 ? 1000 : 2 * delay_us;
      }
      return false;
    }

    // Different message types on one node share the same non-recursive mutex.
    // Track nested callback scopes so recursive spin_some skips a busy node
    // before taking any of its samples or trying to relock its mutex.
    class DdsCallbackScope
    {
    public:
      explicit DdsCallbackScope(const std::mutex *mutex) : mutex_(mutex), previous_(current_)
      {
        current_ = this;
      }
      ~DdsCallbackScope() { current_ = previous_; }
      DdsCallbackScope(const DdsCallbackScope &) = delete;
      DdsCallbackScope &operator=(const DdsCallbackScope &) = delete;

      static bool holds(const std::mutex *mutex)
      {
        for (auto scope = current_; scope; scope = scope->previous_)
          if (scope->mutex_ == mutex) return true;
        return false;
      }

    private:
      const std::mutex *mutex_;
      const DdsCallbackScope *previous_;
      inline static thread_local const DdsCallbackScope *current_ = nullptr;
    };
  }
}
