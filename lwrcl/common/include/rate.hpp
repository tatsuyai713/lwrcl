#ifndef LWRCL_RATE_HPP_
#define LWRCL_RATE_HPP_

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <memory>
#include <thread>
#include <utility>

#include "clock_time_duration.hpp"

namespace lwrcl
{
  class RateBase
  {
  public:
    using SharedPtr = std::shared_ptr<RateBase>;
    using ConstSharedPtr = std::shared_ptr<const RateBase>;
    using WeakPtr = std::weak_ptr<RateBase>;
    using ConstWeakPtr = std::weak_ptr<const RateBase>;
    using UniquePtr = std::unique_ptr<RateBase>;
    virtual ~RateBase() = default;
    virtual bool sleep() = 0;
    virtual bool is_steady() const = 0;
    virtual Clock::ClockType get_type() const = 0;
    virtual void reset() = 0;
  };

  class Rate : public RateBase
  {
  public:
    using SharedPtr = std::shared_ptr<Rate>;
    using ConstWeakPtr = std::weak_ptr<const Rate>;
    using ConstSharedPtr = std::shared_ptr<const Rate>;
    using WeakPtr = std::weak_ptr<Rate>;
    using UniquePtr = std::unique_ptr<Rate>;
    template <typename... Args>
    static SharedPtr make_shared(Args &&...args) { return std::make_shared<Rate>(std::forward<Args>(args)...); }
    // Deprecated in rclcpp: use get_type().
    bool is_steady() const override { return get_type() == Clock::ClockType::STEADY_TIME; }
    explicit Rate(double rate_hz, Clock::SharedPtr clock = std::make_shared<Clock>(Clock::ClockType::SYSTEM_TIME));
    explicit Rate(const Duration &period, Clock::SharedPtr clock = std::make_shared<Clock>(Clock::ClockType::SYSTEM_TIME));

    bool sleep() override;
    Clock::ClockType get_type() const override;
    void reset() override;
    std::chrono::nanoseconds period() const;

  private:
    Duration period_;
    Clock::SharedPtr clock_;
    Time next_time_;
  };

  class WallRate : public Rate
  {
  public:
    using SharedPtr = std::shared_ptr<WallRate>;
    using ConstWeakPtr = std::weak_ptr<const WallRate>;
    using ConstSharedPtr = std::shared_ptr<const WallRate>;
    using WeakPtr = std::weak_ptr<WallRate>;
    using UniquePtr = std::unique_ptr<WallRate>;
    template <typename... Args>
    static SharedPtr make_shared(Args &&...args) { return std::make_shared<WallRate>(std::forward<Args>(args)...); }
    explicit WallRate(double rate_hz);
    explicit WallRate(const Duration &period);
  };

  // rclcpp::GenericRate<Clock> (deprecated in rclcpp: use Rate): a rate on a std::chrono clock.
  // sleep() returns false when the period was already over (and then does not sleep).
  template <class ChronoClock = std::chrono::high_resolution_clock>
  class GenericRate : public RateBase
  {
  public:
    using SharedPtr = std::shared_ptr<GenericRate>;
    using ConstWeakPtr = std::weak_ptr<const GenericRate>;
    using ConstSharedPtr = std::shared_ptr<const GenericRate>;
    using WeakPtr = std::weak_ptr<GenericRate>;
    using UniquePtr = std::unique_ptr<GenericRate>;
    template <typename... Args>
    static SharedPtr make_shared(Args &&...args) { return std::make_shared<GenericRate>(std::forward<Args>(args)...); }

    explicit GenericRate(double rate)
        : GenericRate(period_from_hz(rate))
    {
    }
    explicit GenericRate(std::chrono::nanoseconds period) : period_(period), last_interval_(now_ns())
    {
      if (period_.count() <= 0) throw std::invalid_argument("period must be greater than zero");
    }
    bool sleep() override
    {
      const auto now = now_ns();
      if (now < last_interval_) last_interval_ = now;
      if (last_interval_ > std::chrono::nanoseconds::max() - period_)
        throw std::overflow_error("rate deadline exceeds int64_t range");
      last_interval_ += period_;
      if (now >= last_interval_)
      {
        if (now - period_ > last_interval_) last_interval_ = now;
        return false;
      }
      std::this_thread::sleep_for(last_interval_ - now);
      return true;
    }
    bool is_steady() const override { return ChronoClock::is_steady; }
    Clock::ClockType get_type() const override
    {
      return ChronoClock::is_steady ? Clock::ClockType::STEADY_TIME : Clock::ClockType::SYSTEM_TIME;
    }
    void reset() override { last_interval_ = now_ns(); }
    std::chrono::nanoseconds period() const { return period_; }

  private:
    static std::chrono::nanoseconds period_from_hz(double rate)
    {
      if (!std::isfinite(rate) || rate <= 0)
        throw std::invalid_argument("rate must be finite and greater than zero");
      return Duration::from_seconds(1.0 / rate).to_chrono<std::chrono::nanoseconds>();
    }

    std::chrono::nanoseconds period_;
    std::chrono::nanoseconds last_interval_;
    static std::chrono::nanoseconds now_ns()
    {
      return Duration(ChronoClock::now().time_since_epoch()).template to_chrono<std::chrono::nanoseconds>();
    }
  };
} // namespace lwrcl

#endif // LWRCL_RATE_HPP_
