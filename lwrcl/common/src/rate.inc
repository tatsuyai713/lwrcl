  Rate::Rate(double rate_hz, Clock::SharedPtr clock)
      : Rate(period_from_rate_hz(rate_hz), std::move(clock)) {}

  Rate::Rate(const Duration &period, Clock::SharedPtr clock)
      : period_(checked_rate_period(period)),
        clock_(clock ? std::move(clock) : std::make_shared<Clock>(Clock::ClockType::SYSTEM_TIME)),
        next_time_(clock_->now())
  {
  }

  bool Rate::sleep()
  {
#ifndef LWRCL_ZENOH_PICO
    // The deadline is meaningful only on the source used to calculate it.
    const auto source = clock_->source_generation();
#endif
    const auto now = clock_->now();
    if (now < next_time_)
    {
      // Clock jumped backward; anchor next interval to current time.
      next_time_ = now;
    }
    const auto next_interval = next_time_ + period_;
    if (next_interval <= now)
    {
      // Overrun: advance cleanly without double-sleeping on the next cycle.
      if (now - period_ > next_interval)
      {
        next_time_ = now;
      }
      else
      {
        next_time_ = next_interval;
      }
      return false;
    }
    next_time_ = next_interval;
#ifdef LWRCL_ZENOH_PICO
    return sleep_interruptible((next_interval - now).nanoseconds());
#else
    return clock_->sleep_until_impl(next_interval, source);
#endif
  }

  Clock::ClockType Rate::get_type() const { return clock_->get_clock_type(); }
  void Rate::reset() { next_time_ = clock_->now(); }
  std::chrono::nanoseconds Rate::period() const { return std::chrono::nanoseconds(period_.nanoseconds()); }

  WallRate::WallRate(double rate_hz)
      : Rate(rate_hz, std::make_shared<Clock>(Clock::ClockType::STEADY_TIME)) {}

  WallRate::WallRate(const Duration &period)
      : Rate(period, std::make_shared<Clock>(Clock::ClockType::STEADY_TIME)) {}
