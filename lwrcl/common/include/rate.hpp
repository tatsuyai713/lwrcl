#ifndef LWRCL_RATE_HPP_
#define LWRCL_RATE_HPP_

#include <chrono>
#include <memory>

#include "clock_time_duration.hpp"

namespace lwrcl
{
  class Rate
  {
  public:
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
} // namespace lwrcl

#endif // LWRCL_RATE_HPP_
