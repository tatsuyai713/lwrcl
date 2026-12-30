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
#include "core/timer_dispatch.hpp"

namespace lwrcl
{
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

  class TimerBase : public ITimerBase, public std::enable_shared_from_this<TimerBase>, private detail::TimerDispatch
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
        invalid_period();
        cancel();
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

      std::unique_lock<TimerMutex> callback_lock;
      if (!acquire(node_mutex_, callback_lock)) return false;

      const auto now = clock_.now();
      {
        std::lock_guard<TimerMutex> lock(next_execution_mutex_);
        const int64_t period_ns = period_.nanoseconds();
        if (now < next_execution_time_)
        {
          // Handle backward system-clock jumps so timer does not freeze indefinitely.
          if (clock_.get_clock_type() != Clock::ClockType::STEADY_TIME)
          {
            if (distance_ns(next_execution_time_, now) > static_cast<uint64_t>(period_ns))
            {
              next_execution_time_ = now + period_;
            }
          }
          return false;
        }

        if (period_ns > 0)
        {
          // Preserve phase without multiplying missed periods or subtracting signed
          // timestamps that may straddle the full simulated clock range.
          const auto elapsed = distance_ns(now, next_execution_time_);
          const auto offset = static_cast<int64_t>(elapsed % static_cast<uint64_t>(period_ns));
          next_execution_time_ = now + Duration(period_ns - offset);
        }
        else
        {
          next_execution_time_ = now;
        }
      }

      return run_callback(callback_lock);
    }

    std::chrono::nanoseconds time_until_next_call() const override
    {
      if (stop_flag_.load(std::memory_order_acquire) || is_canceled_.load(std::memory_order_acquire))
      {
        return std::chrono::nanoseconds::max();
      }
      const auto delay = dispatch_delay(node_mutex_);
      if (delay.count() != 0) return delay;
      const auto now = clock_.now();
      std::lock_guard<TimerMutex> lock(next_execution_mutex_);
      if (now >= next_execution_time_)
      {
        return std::chrono::nanoseconds::zero();
      }
      const auto remaining_ns = distance_ns(next_execution_time_, now);
      const int64_t period_ns = period_.nanoseconds();
      if (clock_.get_clock_type() != Clock::ClockType::STEADY_TIME &&
          remaining_ns > static_cast<uint64_t>(period_ns))
      {
        return std::chrono::nanoseconds(period_ns);
      }
      return std::chrono::nanoseconds(static_cast<int64_t>(remaining_ns));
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
      {
        std::lock_guard<TimerMutex> lock(next_execution_mutex_);
        is_canceled_.store(false, std::memory_order_release);
        stop_flag_.store(false, std::memory_order_release);
        next_execution_time_ = clock_.now() + period_;
      }
      std::function<void(size_t)> on_reset;
      {
        std::lock_guard<TimerMutex> lock(reset_callback_mutex_);
        on_reset = on_reset_callback_;
      }
      if (on_reset) on_reset(1);
    }

    // Clock that drives this timer (rclcpp returns a shared pointer).
    Clock::SharedPtr get_clock() const
    {
      return std::make_shared<Clock>(clock_);
    }

    // rclcpp::TimerBase::time_until_trigger(): time until the next call (max when canceled).
    std::chrono::nanoseconds time_until_trigger() const
    {
      return time_until_next_call();
    }

    bool is_steady() const
    {
      return clock_.get_clock_type() == Clock::ClockType::STEADY_TIME;
    }

    using detail::TimerDispatch::lwrcl_set_callback_group;
#ifndef LWRCL_ZENOH_PICO
    // Called by NodeTimersInterface before publishing the timer to the executor.
    void lwrcl_bind_callback_group(CallbackGroup::SharedPtr group, const std::shared_ptr<TimerMutex> &node_mutex)
    {
      node_mutex_ = detail::group_mutex(group, node_mutex);
      lwrcl_set_callback_group(std::move(group));
    }
#endif

    // rclcpp::TimerBase::call(): claims the current period (the next call is one period later)
    // and returns a non-null token, or nullptr when the timer is canceled. execute_callback()
    // then runs the callback, as an executor does.
    std::shared_ptr<void> call()
    {
      if (is_canceled_.load(std::memory_order_acquire)) return nullptr;
      {
        std::lock_guard<TimerMutex> lock(next_execution_mutex_);
        next_execution_time_ = clock_.now() + period_;
      }
      return std::make_shared<bool>(true);
    }
    void execute_callback(const std::shared_ptr<void> &data)
    {
      if (!data) return;
      std::unique_lock<TimerMutex> callback_lock;
      (void)run_callback(callback_lock);
    }
    void execute_callback()
    {
      std::unique_lock<TimerMutex> callback_lock;
      (void)run_callback(callback_lock);
    }
    // rclcpp::TimerBase::exchange_in_use_by_wait_set_state(): guards exclusive wait set membership.
    bool exchange_in_use_by_wait_set_state(bool in_use_state)
    {
      return in_use_by_wait_set_.exchange(in_use_state);
    }
    // rclcpp::TimerBase::set_on_reset_callback(): called with the number of resets that happened
    // before it was set (always 0 here), then on each reset().
    void set_on_reset_callback(std::function<void(size_t)> callback)
    {
      std::lock_guard<TimerMutex> lock(reset_callback_mutex_);
      on_reset_callback_ = std::move(callback);
    }
    void clear_on_reset_callback()
    {
      std::lock_guard<TimerMutex> lock(reset_callback_mutex_);
      on_reset_callback_ = nullptr;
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
    // Precondition: later >= earlier.
    static uint64_t distance_ns(const Time &later, const Time &earlier)
    {
      return static_cast<uint64_t>(later.nanoseconds()) - static_cast<uint64_t>(earlier.nanoseconds());
    }

    bool run_callback(std::unique_lock<TimerMutex> &callback_lock)
    {
#ifndef LWRCL_ZENOH_PICO
      // execute_callback() can also be called directly, bypassing acquire().
      if (node_mutex_ && detail::DdsCallbackScope::holds(node_mutex_.get())) return false;
      detail::DdsCallbackScope scope(node_mutex_.get());
#endif
      if (node_mutex_ && !callback_lock.owns_lock())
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
      invoke(callback_function_);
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
    std::atomic<bool> in_use_by_wait_set_{false};
    TimerMutex reset_callback_mutex_;
    std::function<void(size_t)> on_reset_callback_;
  };

  template <typename CallbackT = std::function<void()>>
  using WallTimer = TimerBase;

} // namespace lwrcl

#endif // LWRCL_TIMER_HPP_
