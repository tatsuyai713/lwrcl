#ifndef LWRCL_TIMER_HPP_
#define LWRCL_TIMER_HPP_

#include <atomic>
#include <chrono>
#include <cstdio>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include "clock_time_duration.hpp"

namespace lwrcl
{

#ifdef LWRCL_ZENOH_PICO
  // All timer operations and user callbacks run on the application thread.
  struct TimerMutex
  {
    void lock() {}
    void unlock() {}
  };
#else
  using TimerMutex = std::mutex;
#endif

  class ITimerBase
  {
  public:
    virtual ~ITimerBase() = default;
    virtual void start() = 0;
    virtual void stop() = 0;
    virtual bool execute_if_ready() = 0;
    virtual std::chrono::nanoseconds time_until_next_call() const = 0;

    ITimerBase(const ITimerBase &) = delete;
    ITimerBase &operator=(const ITimerBase &) = delete;
    ITimerBase(ITimerBase &&) = default;
    ITimerBase &operator=(ITimerBase &&) = default;

  protected:
    ITimerBase() = default;
  };

  class TimerBase : public ITimerBase, public std::enable_shared_from_this<TimerBase>
  {
  public:
    using SharedPtr = std::shared_ptr<TimerBase>;

    TimerBase(
        Duration period, std::function<void()> callback_function,
        std::shared_ptr<TimerMutex> node_mutex, Clock::ClockType clock_type)
        : TimerBase(period, std::move(callback_function), std::move(node_mutex), Clock(clock_type))
    {
    }

    // Timer driven by an existing clock. A copy of a node's ROS_TIME clock
    // shares its state, so the timer follows simulation time (use_sim_time).
    TimerBase(
        Duration period, std::function<void()> callback_function,
        std::shared_ptr<TimerMutex> node_mutex, const Clock &clock)
        : ITimerBase(),
          std::enable_shared_from_this<TimerBase>(),
          period_(period),
          callback_function_(std::move(callback_function)),
          node_mutex_(std::move(node_mutex)),
          clock_(clock),
          next_execution_time_(clock_.now() + period_),
          stop_flag_(false),
          is_canceled_(false)
    {
      if (period_.nanoseconds() < 0)
      {
#ifdef LWRCL_ZENOH_PICO
        cancel();
#else
        throw std::invalid_argument("Timer period must be non-negative");
#endif
      }
    }

    ~TimerBase() override { stop(); }

    TimerBase(const TimerBase &) = delete;
    TimerBase &operator=(const TimerBase &) = delete;
    TimerBase(TimerBase &&) = delete;
    TimerBase &operator=(TimerBase &&) = delete;

    void start() override
    {
      std::lock_guard<TimerMutex> lock(next_execution_mutex_);
      is_canceled_.store(false, std::memory_order_release);
      stop_flag_.store(false, std::memory_order_release);
      next_execution_time_ = clock_.now() + period_;
    }

    void stop() override
    {
      stop_flag_.store(true, std::memory_order_release);
    }

    bool execute_if_ready() override
    {
      if (stop_flag_.load(std::memory_order_acquire) || is_canceled_.load(std::memory_order_acquire))
      {
        return false;
      }

      const auto now = clock_.now();
      {
        std::lock_guard<TimerMutex> lock(next_execution_mutex_);
        const int64_t period_ns = period_.nanoseconds();
        if (now < next_execution_time_)
        {
          // Handle backward system-clock jumps so timer does not freeze indefinitely.
          if (period_ns > 0 && clock_.get_clock_type() != Clock::ClockType::STEADY_TIME)
          {
            const int64_t remaining_ns = (next_execution_time_ - now).nanoseconds();
            if (remaining_ns > period_ns)
            {
              next_execution_time_ = now + period_;
            }
          }
          return false;
        }

        if (period_ns > 0)
        {
          // O(1) catch-up immune to large forward clock jumps (e.g., NTP step).
          const int64_t overdue_ns = (now - next_execution_time_).nanoseconds();
          const int64_t steps = (overdue_ns / period_ns) + 1;
          const int64_t max_steps =
              (std::numeric_limits<int64_t>::max() - next_execution_time_.nanoseconds()) / period_ns;
          if (steps >= max_steps)
          {
            next_execution_time_ = now + period_;
          }
          else
          {
            next_execution_time_ = next_execution_time_ + Duration(steps * period_ns);
          }
        }
        else
        {
          next_execution_time_ = now;
        }
      }

      return execute_callback();
    }

    std::chrono::nanoseconds time_until_next_call() const override
    {
      if (stop_flag_.load(std::memory_order_acquire) || is_canceled_.load(std::memory_order_acquire))
      {
        return std::chrono::nanoseconds::max();
      }
      const auto now = clock_.now();
      std::lock_guard<TimerMutex> lock(next_execution_mutex_);
      if (now >= next_execution_time_)
      {
        return std::chrono::nanoseconds::zero();
      }
      const int64_t remaining_ns = (next_execution_time_ - now).nanoseconds();
      const int64_t period_ns = period_.nanoseconds();
      if (period_ns > 0 && clock_.get_clock_type() != Clock::ClockType::STEADY_TIME && remaining_ns > period_ns)
      {
        return std::chrono::nanoseconds(period_ns);
      }
      return std::chrono::nanoseconds(remaining_ns);
    }

    // Cancel the timer
    void cancel()
    {
      is_canceled_.store(true, std::memory_order_release);
      stop();
    }

    // Check if the timer is canceled
    bool is_canceled() const
    {
      return is_canceled_.load(std::memory_order_acquire);
    }

    // Reset the timer (restart from now + period)
    void reset()
    {
      std::lock_guard<TimerMutex> lock(next_execution_mutex_);
      is_canceled_.store(false, std::memory_order_release);
      stop_flag_.store(false, std::memory_order_release);
      next_execution_time_ = clock_.now() + period_;
    }

    // Clock that drives this timer
    Clock get_clock() const
    {
      return clock_;
    }

    // Get the timer period
    Duration get_period() const
    {
      return period_;
    }

    // Check if the timer is due to fire right now
    bool is_ready() const
    {
      if (is_canceled_.load(std::memory_order_acquire) || stop_flag_.load(std::memory_order_acquire))
      {
        return false;
      }
      std::lock_guard<TimerMutex> lock(next_execution_mutex_);
      return clock_.now() >= next_execution_time_;
    }

  private:
    bool execute_callback()
    {
      std::unique_lock<TimerMutex> callback_lock;
      if (node_mutex_)
      {
        callback_lock = std::unique_lock<TimerMutex>(*node_mutex_);
      }
      if (stop_flag_.load(std::memory_order_acquire) || is_canceled_.load(std::memory_order_acquire))
      {
        return false;
      }
      if (!callback_function_)
      {
        return false;
      }
#ifdef LWRCL_ZENOH_PICO
      callback_function_();
#else
      try
      {
        callback_function_();
      }
      catch (const std::exception &e)
      {
        std::fprintf(stderr, "Exception in timer callback: %s\n", e.what());
      }
      catch (...)
      {
        std::fprintf(stderr, "Unknown exception in timer callback.\n");
      }
#endif
      return true;
    }

    Duration period_;
    std::function<void()> callback_function_;
    std::shared_ptr<TimerMutex> node_mutex_;
    Clock clock_;
    mutable TimerMutex next_execution_mutex_;
    Time next_execution_time_;
    std::atomic<bool> stop_flag_;
    std::atomic<bool> is_canceled_;
  };

  template <typename CallbackT = std::function<void()>>
  using WallTimer = TimerBase;

} // namespace lwrcl

#endif // LWRCL_TIMER_HPP_
