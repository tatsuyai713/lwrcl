  // rclcpp's checks: int64 overflow throws std::overflow_error; mixing clock types in a comparison or
  // a subtraction throws std::runtime_error; a negative seconds value throws std::runtime_error.
  namespace
  {
    inline int64_t checked_add(int64_t a, int64_t b, const char *overflow, const char *underflow)
    {
      if (b > 0 && a > std::numeric_limits<int64_t>::max() - b) throw std::overflow_error(overflow);
      if (b < 0 && a < std::numeric_limits<int64_t>::min() - b) throw std::overflow_error(underflow);
      return a + b;
    }
    inline int64_t checked_sub(int64_t a, int64_t b, const char *overflow, const char *underflow)
    {
      if (b < 0 && a > std::numeric_limits<int64_t>::max() + b) throw std::overflow_error(overflow);
      if (b > 0 && a < std::numeric_limits<int64_t>::min() + b) throw std::overflow_error(underflow);
      return a - b;
    }
    inline void check_same_clock(ClockType a, ClockType b, const char *what)
    {
      if (a != b) throw std::runtime_error(what);
    }
  } // namespace

  Time::Time() : nanoseconds_(0), clock_type_(ClockType::SYSTEM_TIME) {}
  Time::Time(int64_t nanoseconds, ClockType clock_type) : nanoseconds_(nanoseconds), clock_type_(clock_type) {}
  Time::Time(int32_t seconds, uint32_t nanoseconds, ClockType clock_type)
      : nanoseconds_(static_cast<int64_t>(seconds) * 1000000000LL + static_cast<int64_t>(nanoseconds)),
        clock_type_(clock_type)
  {
    if (seconds < 0) throw std::runtime_error("cannot store a negative time point in rclcpp::Time");
  }
  int64_t Time::nanoseconds() const { return nanoseconds_; }
  double Time::seconds() const { return static_cast<double>(nanoseconds_) * 1e-9; }
  Time Time::operator+(const Duration &rhs) const
  {
    return Time(checked_add(nanoseconds_, rhs.nanoseconds(), "addition leads to int64_t overflow",
                            "addition leads to int64_t underflow"),
                clock_type_);
  }
  Time Time::operator-(const Duration &rhs) const
  {
    return Time(checked_sub(nanoseconds_, rhs.nanoseconds(), "time subtraction leads to int64_t overflow",
                            "time subtraction leads to int64_t underflow"),
                clock_type_);
  }
  Duration Time::operator-(const Time &rhs) const
  {
    check_same_clock(clock_type_, rhs.clock_type_, "can't subtract times with different time sources");
    return Duration(checked_sub(nanoseconds_, rhs.nanoseconds_, "time subtraction leads to int64_t overflow",
                                "time subtraction leads to int64_t underflow"));
  }
  Time &Time::operator+=(const Duration &rhs) { return *this = *this + rhs; }
  Time &Time::operator-=(const Duration &rhs) { return *this = *this - rhs; }
  bool Time::operator==(const Time &rhs) const
  {
    check_same_clock(clock_type_, rhs.clock_type_, "can't compare times with different time sources");
    return nanoseconds_ == rhs.nanoseconds_;
  }
  bool Time::operator!=(const Time &rhs) const { return !(*this == rhs); }
  bool Time::operator<(const Time &rhs) const
  {
    check_same_clock(clock_type_, rhs.clock_type_, "can't compare times with different time sources");
    return nanoseconds_ < rhs.nanoseconds_;
  }
  bool Time::operator<=(const Time &rhs) const
  {
    check_same_clock(clock_type_, rhs.clock_type_, "can't compare times with different time sources");
    return nanoseconds_ <= rhs.nanoseconds_;
  }
  bool Time::operator>(const Time &rhs) const { return rhs < *this; }
  bool Time::operator>=(const Time &rhs) const { return rhs <= *this; }

  Duration::Duration() : nanoseconds_(0) {}
  Duration::Duration(int64_t nanoseconds) : nanoseconds_(nanoseconds) {}
  Duration::Duration(int32_t seconds, uint32_t nanoseconds)
      : nanoseconds_(static_cast<int64_t>(seconds) * 1000000000LL + static_cast<int64_t>(nanoseconds)) {}
  int64_t Duration::nanoseconds() const { return nanoseconds_; }
  double Duration::seconds() const { return static_cast<double>(nanoseconds_) * 1e-9; }
  Duration Duration::operator+(const Duration &rhs) const
  {
    return Duration(checked_add(nanoseconds_, rhs.nanoseconds_, "addition leads to int64_t overflow",
                                "addition leads to int64_t underflow"));
  }
  Duration Duration::operator-(const Duration &rhs) const
  {
    return Duration(checked_sub(nanoseconds_, rhs.nanoseconds_, "duration subtraction leads to int64_t overflow",
                                "duration subtraction leads to int64_t underflow"));
  }
  bool Duration::operator==(const Duration &rhs) const { return nanoseconds_ == rhs.nanoseconds_; }
  bool Duration::operator!=(const Duration &rhs) const { return !(*this == rhs); }
  bool Duration::operator<(const Duration &rhs) const { return nanoseconds_ < rhs.nanoseconds_; }
  bool Duration::operator<=(const Duration &rhs) const { return nanoseconds_ <= rhs.nanoseconds_; }
  bool Duration::operator>(const Duration &rhs) const { return nanoseconds_ > rhs.nanoseconds_; }
  bool Duration::operator>=(const Duration &rhs) const { return nanoseconds_ >= rhs.nanoseconds_; }
