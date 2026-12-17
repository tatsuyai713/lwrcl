#ifndef LWRCL_CLOCK_TIME_DURATION_HPP_
#define LWRCL_CLOCK_TIME_DURATION_HPP_

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>

namespace lwrcl
{

  class Duration;

  class Time
  {
  public:
    using SharedPtr = std::shared_ptr<Time>;

    Time();
    Time(int64_t nanoseconds);
    Time(int32_t seconds, uint32_t nanoseconds);

    Time(const Time &) = default;
    Time &operator=(const Time &) = default;
    Time(Time &&) = default;
    Time &operator=(Time &&) = default;

    ~Time() = default;

    static Time max()
    {
      return Time(std::numeric_limits<int64_t>::max());
    }

    int64_t nanoseconds() const;
    double seconds() const;

    Time operator+(const Duration &rhs) const;
    Time operator-(const Duration &rhs) const;
    Duration operator-(const Time &rhs) const;

    bool operator==(const Time &rhs) const;
    bool operator!=(const Time &rhs) const;
    bool operator<(const Time &rhs) const;
    bool operator<=(const Time &rhs) const;
    bool operator>(const Time &rhs) const;
    bool operator>=(const Time &rhs) const;

  private:
    int64_t nanoseconds_;
  };

  class Duration
  {
  public:
    using SharedPtr = std::shared_ptr<Duration>;

    Duration();
    Duration(int64_t nanoseconds);
    Duration(int32_t seconds, uint32_t nanoseconds);

    static Duration from_seconds(double seconds)
    {
      return Duration(std::chrono::duration<double>(seconds));
    }

    static Duration from_nanoseconds(int64_t nanoseconds)
    {
      return Duration(nanoseconds);
    }

    static Duration max()
    {
      return Duration(std::numeric_limits<int64_t>::max());
    }

    template <typename Rep, typename Period>
    Duration(const std::chrono::duration<Rep, Period> &duration)
        : nanoseconds_(std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count())
    {
    }

    Duration(const Duration &) = default;
    Duration &operator=(const Duration &) = default;
    Duration(Duration &&) = default;
    Duration &operator=(Duration &&) = default;

    ~Duration() = default;

    int64_t nanoseconds() const;
    double seconds() const;

    template <typename DurationT>
    DurationT to_chrono() const
    {
      return std::chrono::duration_cast<DurationT>(std::chrono::nanoseconds(nanoseconds_));
    }

    Duration operator+(const Duration &rhs) const;
    Duration operator-(const Duration &rhs) const;
    Duration operator-() const
    {
      return Duration(-nanoseconds_);
    }
    Duration operator*(double scale) const
    {
      return Duration(static_cast<int64_t>(std::llround(static_cast<double>(nanoseconds_) * scale)));
    }
    Duration &operator+=(const Duration &rhs)
    {
      nanoseconds_ += rhs.nanoseconds_;
      return *this;
    }
    Duration &operator-=(const Duration &rhs)
    {
      nanoseconds_ -= rhs.nanoseconds_;
      return *this;
    }

    bool operator==(const Duration &rhs) const;
    bool operator!=(const Duration &rhs) const;
    bool operator<(const Duration &rhs) const;
    bool operator<=(const Duration &rhs) const;
    bool operator>(const Duration &rhs) const;
    bool operator>=(const Duration &rhs) const;

  private:
    int64_t nanoseconds_;
  };

  namespace detail
  {
#ifdef LWRCL_ZENOH_PICO
    struct RosTimeState;
#else
    // State shared by every copy of a ROS_TIME clock. While a ROS time override
    // is active (use_sim_time), now() returns the last time received on /clock
    // instead of the system time.
    struct RosTimeState
    {
      std::atomic<bool> active{false};
      std::atomic<int64_t> nanoseconds{0};
      std::mutex mutex;
      std::condition_variable cv;
      // Called after every override update, e.g. to wake the owning node's spin
      // loop so ROS-time timers are re-evaluated. Guarded by mutex.
      std::function<void()> on_update;
    };
#endif
  } // namespace detail

  class Clock
  {
  public:
    using SharedPtr = std::shared_ptr<Clock>;

    enum class ClockType
    {
      ROS_TIME,
      SYSTEM_TIME,
      STEADY_TIME
    };

    Clock(ClockType type = ClockType::SYSTEM_TIME);

    // Copies share the ROS time override state, so a timer holding a copy of a
    // node's clock follows that node's simulation time.
    Clock(const Clock &) = default;
    Clock &operator=(const Clock &) = default;
    Clock(Clock &&) = default;
    Clock &operator=(Clock &&) = default;

    ~Clock() = default;

    Time now() const;
    ClockType get_clock_type() const;

    // True when this is a ROS_TIME clock driven by /clock (use_sim_time).
    bool ros_time_is_active() const;

    // True once the clock reports a non-zero time (a simulation clock reads
    // zero until the first /clock message arrives).
    bool started() const;

    // Block until now() >= until. Follows simulation time while it is active.
    // Returns false if lwrcl was shut down before the time was reached.
    bool sleep_until(const Time &until);
    bool sleep_for(const Duration &rel);

    // ROS time override control (used by the node's time source).
    void enable_ros_time_override();
    void disable_ros_time_override();
    void set_ros_time_override(const Time &time);
    void set_ros_time_update_callback(std::function<void()> callback);

  private:
    ClockType type_;
    std::shared_ptr<detail::RosTimeState> ros_state_;
  };

  // Standard ROS 2 rcl_clock_type_t-compatible constants
  inline constexpr Clock::ClockType RCL_ROS_TIME = Clock::ClockType::ROS_TIME;
  inline constexpr Clock::ClockType RCL_SYSTEM_TIME = Clock::ClockType::SYSTEM_TIME;
  inline constexpr Clock::ClockType RCL_STEADY_TIME = Clock::ClockType::STEADY_TIME;

} // namespace lwrcl

// Global ROS 2 clock type constants for drop-in rclcpp compatibility
using lwrcl::RCL_ROS_TIME;
using lwrcl::RCL_STEADY_TIME;
using lwrcl::RCL_SYSTEM_TIME;

#endif // LWRCL_CLOCK_TIME_DURATION_HPP_
