#pragma once

#include <mutex>

namespace lwrcl
{
  namespace detail
  {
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
