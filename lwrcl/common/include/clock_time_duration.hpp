#ifndef LWRCL_CLOCK_TIME_DURATION_HPP_
#define LWRCL_CLOCK_TIME_DURATION_HPP_

#include "core/features.hpp"
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <ratio>
#include <stdexcept>
#include <vector>
#include <type_traits>
#include <utility>

// builtin_interfaces::msg::Duration has the same members as builtin_interfaces::msg::Time
// (int32 sec, uint32 nanosec), so it can only be told apart by name. The generated class (Cyclone DDS
// and Zenoh/Native idlcxx, fastddsgen, rtiddsgen) is declared as a class in this namespace.
namespace builtin_interfaces
{
  namespace msg
  {
    class Duration;
  } // namespace msg
} // namespace builtin_interfaces

// rmw_time_t (qos.hpp defines it; Duration::to_rmw_time() and from_rmw_time() are defined there).
struct RMWDuration;

namespace lwrcl
{

  class Duration;
  class Clock;

  // The clock types of rcl_clock_type_t. Clock::ClockType names the same enum.
  enum class ClockType
  {
    ROS_TIME,
    SYSTEM_TIME,
    STEADY_TIME
  };

  namespace detail
  {
    // builtin_interfaces::msg::Time of the message library in use (see Time below): a class whose
    // sec is a signed 32-bit integer and whose nanosec is an unsigned 32-bit integer, either as
    // public fields or as rtiddsgen/fastddsgen accessors (T &sec() and T sec() const), and which is
    // not builtin_interfaces::msg::Duration.
    template <class T>
    struct is_int32 : std::integral_constant<bool, std::is_integral<T>::value && !std::is_same<T, bool>::value &&
                                                       std::is_same<T, std::remove_cv_t<T>>::value &&
                                                       std::is_signed<T>::value && sizeof(T) == 4>
    {
    };
    template <class T>
    struct is_uint32 : std::integral_constant<bool, std::is_integral<T>::value && !std::is_same<T, bool>::value &&
                                                       std::is_same<T, std::remove_cv_t<T>>::value &&
                                                        std::is_unsigned<T>::value && sizeof(T) == 4>
    {
    };
    template <class M, class = void>
    struct has_time_fields : std::false_type
    {
    };
    template <class M>
    struct has_time_fields<M, std::void_t<decltype(std::declval<M &>().sec), decltype(std::declval<M &>().nanosec)>>
        : std::integral_constant<bool, is_int32<decltype(std::declval<M &>().sec)>::value &&
                                           is_uint32<decltype(std::declval<M &>().nanosec)>::value>
    {
    };
    template <class M, class = void>
    struct has_time_accessors : std::false_type
    {
    };
    template <class M>
    struct has_time_accessors<M, std::void_t<decltype(std::declval<M &>().sec()), decltype(std::declval<M &>().nanosec()),
                                             decltype(std::declval<const M &>().sec()),
                                             decltype(std::declval<const M &>().nanosec())>>
        : std::integral_constant<
              bool, std::is_lvalue_reference<decltype(std::declval<M &>().sec())>::value &&
                        std::is_lvalue_reference<decltype(std::declval<M &>().nanosec())>::value &&
                        is_int32<std::remove_reference_t<decltype(std::declval<M &>().sec())>>::value &&
                        is_uint32<std::remove_reference_t<decltype(std::declval<M &>().nanosec())>>::value &&
                        is_int32<std::decay_t<decltype(std::declval<const M &>().sec())>>::value &&
                        is_uint32<std::decay_t<decltype(std::declval<const M &>().nanosec())>>::value>
    {
    };
    template <class M>
    struct is_time_message
        : std::integral_constant<bool, std::is_class<M>::value && !std::is_const<M>::value &&
                                           !std::is_same<M, ::builtin_interfaces::msg::Duration>::value &&
                                           (has_time_fields<M>::value || has_time_accessors<M>::value)>
    {
    };
    template <class M>
    struct is_duration_message
        : std::integral_constant<bool, std::is_class<M>::value && !std::is_const<M>::value &&
                                           std::is_same<M, ::builtin_interfaces::msg::Duration>::value &&
                                           (has_time_fields<M>::value || has_time_accessors<M>::value)>
    {
    };
    inline void split_nanoseconds(int64_t total, int32_t &sec_out, uint32_t &nanosec_out)
    {
      int64_t sec = total / 1000000000;
      int64_t nanosec = total % 1000000000;
      if (nanosec < 0)
      {
        --sec;
        nanosec += 1000000000;
      }
      if (sec > std::numeric_limits<int32_t>::max())
      {
        sec = std::numeric_limits<int32_t>::max();
        nanosec = 999999999;
      }
      else if (sec < std::numeric_limits<int32_t>::min())
      {
        sec = std::numeric_limits<int32_t>::min();
        nanosec = 0;
      }
      sec_out = static_cast<int32_t>(sec);
      nanosec_out = static_cast<uint32_t>(nanosec);
    }
    template <class M>
    int64_t time_message_sec(const M &m)
    {
      if constexpr (has_time_fields<M>::value)
        return m.sec;
      else
        return m.sec();
    }
    template <class M>
    int64_t time_message_nanosec(const M &m)
    {
      if constexpr (has_time_fields<M>::value)
        return m.nanosec;
      else
        return m.nanosec();
    }
    template <class M>
    void set_time_message(M &m, int32_t sec, uint32_t nanosec)
    {
      if constexpr (has_time_fields<M>::value)
      {
        m.sec = sec;
        m.nanosec = nanosec;
      }
      else
      {
        m.sec() = sec;
        m.nanosec() = nanosec;
      }
    }
  } // namespace detail

  class Time
  {
  public:
    using SharedPtr = std::shared_ptr<Time>;

    // As rclcpp::Time: a time point of a clock type (RCL_SYSTEM_TIME unless given). Comparing or
    // subtracting times of different clock types throws std::runtime_error, an int64 overflow in
    // arithmetic throws std::overflow_error, and a negative seconds value throws std::runtime_error,
    // as rclcpp. Unlike rclcpp, Time(int64_t) is implicit.
    Time();
    Time(int64_t nanoseconds, ClockType clock_type = ClockType::SYSTEM_TIME);
    Time(int32_t seconds, uint32_t nanoseconds, ClockType clock_type = ClockType::SYSTEM_TIME);

    Time(const Time &) = default;
    Time &operator=(const Time &) = default;
    Time(Time &&) = default;
    Time &operator=(Time &&) = default;

    ~Time() = default;

    // As rclcpp: {INT32_MAX s, 999999999 ns}.
    static Time max(ClockType clock_type = ClockType::SYSTEM_TIME)
    {
      return Time(std::numeric_limits<int32_t>::max(), 999999999, clock_type);
    }

    // As rclcpp::Time: built from, and converted to, builtin_interfaces::msg::Time, so that
    // "msg.header.stamp = node->now();", "rclcpp::Time t = msg.header.stamp;",
    // "rclcpp::Time(msg.header.stamp)" and "rclcpp::Time(msg.header.stamp, RCL_ROS_TIME)" compile
    // unchanged (a time from a message is RCL_ROS_TIME unless given). Only
    // builtin_interfaces::msg::Time matches (see detail::is_time_message), which keeps this header
    // free of the generated types. builtin_interfaces::msg::Duration does not convert.
    // As rclcpp, a stamp with negative seconds throws std::runtime_error. Converting a time outside
    // the int32 sec range to a stamp saturates to the first or last representable stamp.
    template <class Message, std::enable_if_t<detail::is_time_message<Message>::value, int> = 0>
    Time(const Message &stamp, ClockType clock_type = ClockType::ROS_TIME)
        : Time(checked_stamp_nanoseconds(detail::time_message_sec(stamp), detail::time_message_nanosec(stamp)),
               clock_type)
    {
    }

    template <class Message, std::enable_if_t<detail::is_time_message<Message>::value, int> = 0>
    operator Message() const
    {
      int32_t sec = 0;
      uint32_t nanosec = 0;
      detail::split_nanoseconds(nanoseconds(), sec, nanosec);
      Message stamp{};
      detail::set_time_message(stamp, sec, nanosec);
      return stamp;
    }

    ClockType get_clock_type() const { return clock_type_; }

    int64_t nanoseconds() const;
    double seconds() const;

    Time operator+(const Duration &rhs) const;
    Time operator-(const Duration &rhs) const;
    Duration operator-(const Time &rhs) const;
    Time &operator+=(const Duration &rhs);
    Time &operator-=(const Duration &rhs);

    bool operator==(const Time &rhs) const;
    bool operator!=(const Time &rhs) const;
    bool operator<(const Time &rhs) const;
    bool operator<=(const Time &rhs) const;
    bool operator>(const Time &rhs) const;
    bool operator>=(const Time &rhs) const;

  private:
    static int64_t checked_stamp_nanoseconds(int64_t sec, int64_t nanosec)
    {
      if (sec < 0) throw std::runtime_error("cannot store a negative time point in rclcpp::Time");
      return sec * 1000000000 + nanosec;
    }

    int64_t nanoseconds_;
    ClockType clock_type_;
  };

  struct rcl_duration_t
  {
    int64_t nanoseconds = 0;
  };

  class Duration
  {
  public:
    using SharedPtr = std::shared_ptr<Duration>;

    Duration();
    Duration(int64_t nanoseconds);
    Duration(int32_t seconds, uint32_t nanoseconds);
    explicit Duration(const rcl_duration_t &duration) : nanoseconds_(duration.nanoseconds) {}

    static Duration from_seconds(double seconds)
    {
      return Duration(std::chrono::duration<double>(seconds));
    }

    static Duration from_nanoseconds(int64_t nanoseconds)
    {
      return Duration(nanoseconds);
    }

    // As rclcpp: {INT32_MAX s, 999999999 ns}.
    static Duration max()
    {
      return Duration(std::numeric_limits<int32_t>::max(), 999999999);
    }

    // rmw_time_t conversions (defined in qos.hpp). to_rmw_time() throws std::runtime_error for a
    // negative duration, as rclcpp.
    static Duration from_rmw_time(const ::RMWDuration &duration);
    ::RMWDuration to_rmw_time() const;

    template <typename Rep, typename Period>
    Duration(const std::chrono::duration<Rep, Period> &duration)
        : nanoseconds_(chrono_nanoseconds(duration))
    {
    }

    // As rclcpp::Duration: built from, and converted to, builtin_interfaces::msg::Duration.
    template <class Message, std::enable_if_t<detail::is_duration_message<Message>::value, int> = 0>
    Duration(const Message &duration)
        : nanoseconds_(detail::time_message_sec(duration) * 1000000000 + detail::time_message_nanosec(duration))
    {
    }

    template <class Message, std::enable_if_t<detail::is_duration_message<Message>::value, int> = 0>
    operator Message() const
    {
      int32_t sec = 0;
      uint32_t nanosec = 0;
      detail::split_nanoseconds(nanoseconds_, sec, nanosec);
      Message duration{};
      detail::set_time_message(duration, sec, nanosec);
      return duration;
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
      if (nanoseconds_ == std::numeric_limits<int64_t>::min())
        throw std::overflow_error("duration negation leads to int64_t overflow");
      return Duration(-nanoseconds_);
    }
    // rclcpp truncates fractional nanoseconds toward zero.
    Duration operator*(double scale) const
    {
      if (!std::isfinite(scale)) throw std::runtime_error("abnormal scale in rclcpp::Duration");
      // Preserve every bit even when long double has only 53 bits of precision.
      if (scale == 1.0) return *this;
      if (scale == -1.0) return -(*this);
      return Duration(checked_nanoseconds(static_cast<long double>(nanoseconds_) * scale));
    }
    Duration &operator*=(double scale)
    {
      *this = *this * scale;
      return *this;
    }
    Duration &operator+=(const Duration &rhs)
    {
      *this = *this + rhs;
      return *this;
    }
    Duration &operator-=(const Duration &rhs)
    {
      *this = *this - rhs;
      return *this;
    }

    bool operator==(const Duration &rhs) const;
    bool operator!=(const Duration &rhs) const;
    bool operator<(const Duration &rhs) const;
    bool operator<=(const Duration &rhs) const;
    bool operator>(const Duration &rhs) const;
    bool operator>=(const Duration &rhs) const;

  private:
    static int64_t checked_nanoseconds(long double value)
    {
      // 2^63 is exactly representable even when INT64_MAX rounds up to it.
      if (std::isnan(value)) throw std::runtime_error("invalid duration");
      if (value >= 0x1p63L) throw std::overflow_error("duration exceeds int64_t range");
      if (value < -0x1p63L) throw std::underflow_error("duration below int64_t range");
      return static_cast<int64_t>(value);
    }

    template <typename Rep, typename Period>
    static int64_t chrono_nanoseconds(const std::chrono::duration<Rep, Period> &duration)
    {
      if constexpr (std::is_floating_point_v<Rep>)
      {
        using FloatingNs = std::chrono::duration<Rep, std::nano>;
        return checked_nanoseconds(std::chrono::duration_cast<FloatingNs>(duration).count());
      }
      else if constexpr (std::is_integral_v<Rep>)
      {
        // duration_cast multiplies before dividing, so its intermediate can
        // overflow even when the result fits (for example, a 3 Hz clock).
        using Ratio = std::ratio_divide<Period, std::nano>;
        const auto ticks = duration.count();
        if constexpr (Ratio::den == 1)
        {
          if (ticks > std::numeric_limits<int64_t>::max() / Ratio::num)
            throw std::overflow_error("duration exceeds int64_t range");
          if constexpr (std::is_signed_v<Rep>)
            if (ticks < std::numeric_limits<int64_t>::min() / Ratio::num)
              throw std::underflow_error("duration below int64_t range");
          return static_cast<int64_t>(ticks) * Ratio::num;
        }
#if defined(__SIZEOF_INT128__)
        const auto ns = static_cast<__int128_t>(ticks) * Ratio::num / Ratio::den;
        if (ns > std::numeric_limits<int64_t>::max())
          throw std::overflow_error("duration exceeds int64_t range");
        if (ns < std::numeric_limits<int64_t>::min())
          throw std::underflow_error("duration below int64_t range");
        return static_cast<int64_t>(ns);
#else
        return checked_nanoseconds(static_cast<long double>(ticks) * Ratio::num / Ratio::den);
#endif
      }
      else
      {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count();
      }
    }

    int64_t nanoseconds_;
  };

  // rcl's time jump types (rcl/time.h) for Clock::create_jump_callback().
  enum rcl_clock_change_t
  {
    RCL_ROS_TIME_NO_CHANGE = 1,
    RCL_ROS_TIME_ACTIVATED = 2,
    RCL_ROS_TIME_DEACTIVATED = 3,
    RCL_SYSTEM_TIME_NO_CHANGE = 4
  };
  struct rcl_time_jump_t
  {
    rcl_clock_change_t clock_change = RCL_ROS_TIME_NO_CHANGE;
    rcl_duration_t delta;
  };
  struct rcl_jump_threshold_t
  {
    bool on_clock_change = false;
    rcl_duration_t min_forward;
    rcl_duration_t min_backward;
  };

  // rclcpp::JumpHandler: kept by the caller of create_jump_callback(); the clock holds it weakly.
  class JumpHandler
  {
  public:
    using SharedPtr = std::shared_ptr<JumpHandler>;
    using pre_callback_t = std::function<void()>;
    using post_callback_t = std::function<void(const rcl_time_jump_t &)>;
    JumpHandler(pre_callback_t pre, post_callback_t post, const rcl_jump_threshold_t &threshold)
        : pre_callback(std::move(pre)), post_callback(std::move(post)), notice_threshold(threshold)
    {
    }
    pre_callback_t pre_callback;
    post_callback_t post_callback;
    rcl_jump_threshold_t notice_threshold;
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
      // Detect even a rapid disable/enable pair while a sleeper is waiting.
      std::atomic<uint64_t> source_changes{0};
      std::atomic<int64_t> nanoseconds{0};
      std::mutex mutex;
      std::condition_variable cv;
      // Called after every override update, e.g. to wake the owning node's spin
      // loop so ROS-time timers are re-evaluated. Guarded by mutex.
      std::function<void()> on_update;
      // Clock::create_jump_callback() handlers. Guarded by mutex.
      std::vector<std::weak_ptr<JumpHandler>> jump_handlers;
    };

    // The handlers whose threshold a jump crosses (rcl's rules), called without the state lock.
    inline std::vector<std::shared_ptr<JumpHandler>> jump_handlers_for(RosTimeState &state, const rcl_time_jump_t &jump)
    {
      std::vector<std::shared_ptr<JumpHandler>> out;
      std::lock_guard<std::mutex> lock(state.mutex);
      for (auto it = state.jump_handlers.begin(); it != state.jump_handlers.end();)
      {
        auto handler = it->lock();
        if (!handler)
        {
          it = state.jump_handlers.erase(it);
          continue;
        }
        ++it;
        const auto &t = handler->notice_threshold;
        const bool change = jump.clock_change == RCL_ROS_TIME_ACTIVATED || jump.clock_change == RCL_ROS_TIME_DEACTIVATED;
        if ((change && t.on_clock_change) ||
            (!change && t.min_forward.nanoseconds > 0 && jump.delta.nanoseconds >= t.min_forward.nanoseconds) ||
            (!change && t.min_backward.nanoseconds < 0 && jump.delta.nanoseconds <= t.min_backward.nanoseconds))
          out.push_back(std::move(handler));
      }
      return out;
    }
#endif
  } // namespace detail

  class Clock
  {
  public:
    using SharedPtr = std::shared_ptr<Clock>;

    using ConstSharedPtr = std::shared_ptr<const Clock>;
    using ClockType = ::lwrcl::ClockType;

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
    // Returns false on shutdown or a switch between simulated and system time.
    bool sleep_until(const Time &until);
    bool sleep_for(const Duration &rel);

    // rclcpp::Clock::wait_until_started(): blocks until started() (a ROS clock under use_sim_time
    // waits for the first /clock message); false on shutdown or when the timeout passes.
    bool wait_until_started();
    bool wait_until_started(const Duration &timeout, const Duration &wait_tick_ns = Duration(0, 10000000));

#if LWRCL_HAS_CLOCK_OVERRIDE
    // rclcpp::Clock::create_jump_callback(): pre_callback before and post_callback after a ROS time
    // jump that crosses the threshold, or a switch of use_sim_time when on_clock_change is set.
    // Only a ROS_TIME clock jumps; on other clocks the handlers are never called (as rcl).
    JumpHandler::SharedPtr create_jump_callback(JumpHandler::pre_callback_t pre_callback,
                                                JumpHandler::post_callback_t post_callback,
                                                const rcl_jump_threshold_t &threshold);

    // ROS time override control (used by the node's time source).
    void enable_ros_time_override();
    void disable_ros_time_override();
    void set_ros_time_override(const Time &time);
#endif
    void set_ros_time_update_callback(std::function<void()> callback);

  private:
#ifndef LWRCL_ZENOH_PICO
    friend class Rate;
    uint64_t source_generation() const
    {
      return ros_state_ ? ros_state_->source_changes.load(std::memory_order_acquire) : 0;
    }
    bool sleep_until_impl(const Time &until, uint64_t source);
#endif
    ClockType type_;
    std::shared_ptr<detail::RosTimeState> ros_state_;
  };

  inline Time operator+(const Duration &lhs, const Time &rhs) { return rhs + lhs; }

  // As rclcpp: builtin_interfaces::msg::Time + / - Duration.
  template <class Message, std::enable_if_t<detail::is_time_message<Message>::value, int> = 0>
  Message operator+(const Message &lhs, const Duration &rhs)
  {
    return Time(lhs) + rhs;
  }
  template <class Message, std::enable_if_t<detail::is_time_message<Message>::value, int> = 0>
  Message operator-(const Message &lhs, const Duration &rhs)
  {
    return Time(lhs) - rhs;
  }

  // Standard ROS 2 rcl_clock_type_t-compatible constants
  using rcl_clock_type_t = ClockType;
  inline constexpr Clock::ClockType RCL_ROS_TIME = Clock::ClockType::ROS_TIME;
  inline constexpr Clock::ClockType RCL_SYSTEM_TIME = Clock::ClockType::SYSTEM_TIME;
  inline constexpr Clock::ClockType RCL_STEADY_TIME = Clock::ClockType::STEADY_TIME;

} // namespace lwrcl

// Global ROS 2 clock type constants for drop-in rclcpp compatibility
using lwrcl::rcl_clock_type_t;
using lwrcl::RCL_ROS_TIME;
using lwrcl::RCL_STEADY_TIME;
using lwrcl::RCL_SYSTEM_TIME;
using lwrcl::rcl_clock_change_t;
using lwrcl::rcl_duration_t;
using lwrcl::rcl_jump_threshold_t;
using lwrcl::rcl_time_jump_t;
using lwrcl::RCL_ROS_TIME_ACTIVATED;
using lwrcl::RCL_ROS_TIME_DEACTIVATED;
using lwrcl::RCL_ROS_TIME_NO_CHANGE;
using lwrcl::RCL_SYSTEM_TIME_NO_CHANGE;

#endif // LWRCL_CLOCK_TIME_DURATION_HPP_
