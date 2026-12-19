#ifndef LWRCL_RATE_HPP_
#define LWRCL_RATE_HPP_

#include <chrono>
#include <memory>
#include <thread>
#include <utility>

#include "clock_time_duration.hpp"

namespace lwrcl
{
  class Rate
  {
  public:
    using SharedPtr = std::shared_ptr<Rate>;
    using ConstSharedPtr = std::shared_ptr<const Rate>;
    using WeakPtr = std::weak_ptr<Rate>;
    using UniquePtr = std::unique_ptr<Rate>;
    template <typename... Args>
    static SharedPtr make_shared(Args &&...args) { return std::make_shared<Rate>(std::forward<Args>(args)...); }
    // Deprecated in rclcpp: use get_type().
    bool is_steady() const { return get_type() == Clock::ClockType::STEADY_TIME; }
    explicit Rate(double rate_hz, Clock::SharedPtr clock = std::make_shared<Clock>(Clock::ClockType::SYSTEM_TIME));
    explicit Rate(const Duration &period, Clock::SharedPtr clock = std::make_shared<Clock>(Clock::ClockType::SYSTEM_TIME));

    bool sleep();
    Clock::ClockType get_type() const;
    void reset();
    std::chrono::nanoseconds period() const;

  private:
    Duration period_;
    Clock::SharedPtr clock_;
    Time next_time_;
  };

  class WallRate
  {
  public:
    using SharedPtr = std::shared_ptr<WallRate>;
    using ConstSharedPtr = std::shared_ptr<const WallRate>;
    using WeakPtr = std::weak_ptr<WallRate>;
    using UniquePtr = std::unique_ptr<WallRate>;
    template <typename... Args>
    static SharedPtr make_shared(Args &&...args) { return std::make_shared<WallRate>(std::forward<Args>(args)...); }
    // Deprecated in rclcpp: use get_type().
    bool is_steady() const { return get_type() == Clock::ClockType::STEADY_TIME; }
    explicit WallRate(double rate_hz);
    explicit WallRate(const Duration &period);

    bool sleep();
    Clock::ClockType get_type() const;
    void reset();
    std::chrono::nanoseconds period() const;

  private:
    Duration period_;
    Clock::SharedPtr clock_;
    Time next_time_;
  };
  // rclcpp::GenericRate<Clock> (deprecated in rclcpp: use Rate): a rate on a std::chrono clock.
  // sleep() returns false when the period was already over (and then does not sleep).
  template <class ChronoClock = std::chrono::high_resolution_clock>
  class GenericRate
  {
  public:
    using SharedPtr = std::shared_ptr<GenericRate>;
    explicit GenericRate(double rate)
        : period_(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(1.0 / rate))),
          last_interval_(ChronoClock::now())
    {
    }
    explicit GenericRate(std::chrono::nanoseconds period) : period_(period), last_interval_(ChronoClock::now()) {}
    bool sleep()
    {
      auto now = ChronoClock::now();
      auto next_interval = last_interval_ + period_;
      if (now < last_interval_) next_interval = now + period_;
      auto time_to_sleep = next_interval - now;
      last_interval_ += period_;
      if (time_to_sleep <= std::chrono::seconds(0))
      {
        if (now > next_interval + period_) last_interval_ = now + period_;
        return false;
      }
      std::this_thread::sleep_for(time_to_sleep);
      return true;
    }
    bool is_steady() const { return ChronoClock::is_steady; }
    Clock::ClockType get_type() const
    {
      return ChronoClock::is_steady ? Clock::ClockType::STEADY_TIME : Clock::ClockType::SYSTEM_TIME;
    }
    void reset() { last_interval_ = ChronoClock::now(); }
    std::chrono::nanoseconds period() const { return period_; }

  private:
    std::chrono::nanoseconds period_;
    typename ChronoClock::time_point last_interval_;
  };
} // namespace lwrcl

#endif // LWRCL_RATE_HPP_
