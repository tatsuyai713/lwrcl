  Rate::Rate(double rate_hz, Clock::SharedPtr clock)
      : Rate(period_from_rate_hz(rate_hz), std::move(clock)) {}

  Rate::Rate(const Duration &period, Clock::SharedPtr clock)
      : period_(period),
        clock_(clock ? std::move(clock) : std::make_shared<Clock>(Clock::ClockType::SYSTEM_TIME)),
        next_time_(clock_->now())
  {
    if (period_.nanoseconds() <= 0)
    {
#ifdef LWRCL_ZENOH_PICO
      period_ = Duration(1);
#else
      throw std::invalid_argument("period must be greater than zero");
#endif
    }
  }

  bool Rate::sleep()
  {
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
      if (now > next_interval + period_)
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
    if (clock_->ros_time_is_active())
    {
      return clock_->sleep_until(next_interval);
    }
    return sleep_interruptible((next_interval - now).nanoseconds());
  }

  Clock::ClockType Rate::get_type() const { return clock_->get_clock_type(); }
  void Rate::reset() { next_time_ = clock_->now(); }
  std::chrono::nanoseconds Rate::period() const { return std::chrono::nanoseconds(period_.nanoseconds()); }

  WallRate::WallRate(double rate_hz) : WallRate(period_from_rate_hz(rate_hz)) {}

  WallRate::WallRate(const Duration &period)
      : period_(period),
        clock_(std::make_shared<Clock>(Clock::ClockType::STEADY_TIME)),
        next_time_(clock_->now())
  {
    if (period_.nanoseconds() <= 0)
    {
#ifdef LWRCL_ZENOH_PICO
      period_ = Duration(1);
#else
      throw std::invalid_argument("period must be greater than zero");
#endif
    }
  }

  bool WallRate::sleep()
  {
    const auto now = clock_->now();
    if (now < next_time_)
    {
      next_time_ = now;
    }
    const auto next_interval = next_time_ + period_;
    if (next_interval <= now)
    {
      if (now > next_interval + period_)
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
    return sleep_interruptible((next_interval - now).nanoseconds());
  }

  Clock::ClockType WallRate::get_type() const { return clock_->get_clock_type(); }
  void WallRate::reset() { next_time_ = clock_->now(); }
  std::chrono::nanoseconds WallRate::period() const { return std::chrono::nanoseconds(period_.nanoseconds()); }
