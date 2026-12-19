/**
 * @file test_clock_time_duration.cpp
 * @brief Test: Clock, Time, Duration arithmetic and comparison
 *
 * Covers: Clock::now, Time arithmetic (+/-), Duration arithmetic,
 *         comparison operators, seconds(), nanoseconds()
 */
#include <gtest/gtest.h>
#include <chrono>

#include "rclcpp/rclcpp.hpp"

TEST(ClockTest, SystemClockNow) {
  lwrcl::Clock clock(lwrcl::Clock::ClockType::SYSTEM_TIME);
  auto now = clock.now();
  EXPECT_GT(now.nanoseconds(), 0);
  EXPECT_GT(now.seconds(), 0.0);
}

TEST(ClockTest, SteadyClockNow) {
  lwrcl::Clock clock(lwrcl::Clock::ClockType::STEADY_TIME);
  auto now = clock.now();
  EXPECT_GT(now.nanoseconds(), 0);
}

TEST(TimeTest, ConstructFromSeconds) {
  lwrcl::Time t(5, 500000000u); // 5.5 s
  EXPECT_EQ(t.nanoseconds(), 5500000000LL);
  EXPECT_DOUBLE_EQ(t.seconds(), 5.5);
}

TEST(TimeTest, ComparisonOperators) {
  lwrcl::Time t1(1000000000LL); // 1 s
  lwrcl::Time t2(2000000000LL); // 2 s
  EXPECT_TRUE(t1 < t2);
  EXPECT_TRUE(t2 > t1);
  EXPECT_TRUE(t1 != t2);
  EXPECT_TRUE(t1 <= t2);
  EXPECT_TRUE(t2 >= t1);
  EXPECT_TRUE(t1 == lwrcl::Time(1000000000LL));
}

TEST(DurationTest, ConstructFromNanoseconds) {
  lwrcl::Duration d(1000000000LL);
  EXPECT_EQ(d.nanoseconds(), 1000000000LL);
  EXPECT_DOUBLE_EQ(d.seconds(), 1.0);
}

TEST(DurationTest, ConstructFromChrono) {
  lwrcl::Duration d(std::chrono::milliseconds(500));
  EXPECT_EQ(d.nanoseconds(), 500000000LL);
}

TEST(DurationTest, ArithmeticOperators) {
  lwrcl::Duration d1(1000000000LL);
  lwrcl::Duration d2(500000000LL);
  auto sum = d1 + d2;
  EXPECT_EQ(sum.nanoseconds(), 1500000000LL);
  auto diff = d1 - d2;
  EXPECT_EQ(diff.nanoseconds(), 500000000LL);
}

TEST(DurationTest, ComparisonOperators) {
  lwrcl::Duration d1(100);
  lwrcl::Duration d2(200);
  EXPECT_TRUE(d1 < d2);
  EXPECT_TRUE(d1 != d2);
  EXPECT_TRUE(d1 <= d2);
}

TEST(TimeTest, AddDuration) {
  lwrcl::Time t(1000000000LL);
  lwrcl::Duration d(500000000LL);
  auto result = t + d;
  EXPECT_EQ(result.nanoseconds(), 1500000000LL);
}

TEST(TimeTest, SubtractDuration) {
  lwrcl::Time t(2000000000LL);
  lwrcl::Duration d(500000000LL);
  auto result = t - d;
  EXPECT_EQ(result.nanoseconds(), 1500000000LL);
}

TEST(TimeTest, DifferenceTwoTimes) {
  lwrcl::Time t1(2000000000LL);
  lwrcl::Time t2(500000000LL);
  auto diff = t1 - t2;
  EXPECT_EQ(diff.nanoseconds(), 1500000000LL);
}

// rclcpp compatibility: lwrcl::Time converts to and from builtin_interfaces::msg::Time of the message
// library the backend uses, so user code written for rclcpp compiles unchanged.
//
// Accepted: a class (not builtin_interfaces::msg::Duration) whose sec is a signed 32-bit integer and
// whose nanosec is an unsigned 32-bit integer, as public fields (idlcxx for Zenoh, Native and Cyclone
// DDS) or as T &sec() / T sec() const accessors (fastddsgen, rtiddsgen).
//
// Differences from rclcpp::Time that remain on purpose:
//  - Negative times convert in both directions: a message {sec: -2, nanosec: 5e8} is -1.5 s and
//    Time(-1.5 s) becomes {sec: -2, nanosec: 5e8} (sec floored, nanosec in [0, 1e9)). rclcpp throws
//    std::runtime_error for a negative stamp.
//  - A Time outside the int32 sec range (e.g. Time::max()) saturates to {INT32_MAX, 999999999} or
//    {INT32_MIN, 0}; rclcpp throws std::overflow_error there.
//  - Time(msg, clock_type) accepts the clock type but lwrcl::Time does not store one, so
//    get_clock_type() is not available on Time and comparisons never check clock types.
#include <cstdint>
#include <limits>
#include <string>
#include <type_traits>

#if __has_include("builtin_interfaces/msg/duration.hpp")
#include "builtin_interfaces/msg/duration.hpp"
#else
namespace builtin_interfaces
{
  namespace msg
  {
    class Duration
    {
    public:
      int32_t sec = 0;
      uint32_t nanosec = 0;
    };
  } // namespace msg
} // namespace builtin_interfaces
#endif

namespace stamp_test
{
  struct FieldStamp
  {
    int32_t sec = 0;
    uint32_t nanosec = 0;
  };

  // Shape of a fastddsgen / rtiddsgen builtin_interfaces::msg::Time.
  class AccessorStamp
  {
  public:
    int32_t &sec() { return sec_; }
    int32_t sec() const { return sec_; }
    uint32_t &nanosec() { return nanosec_; }
    uint32_t nanosec() const { return nanosec_; }

  private:
    int32_t sec_ = 0;
    uint32_t nanosec_ = 0;
  };

  struct PointerNanosec
  {
    double sec;
    std::string *nanosec;
  };
  struct DoubleSec
  {
    double sec;
    uint32_t nanosec;
  };
  struct Int64Sec
  {
    int64_t sec;
    uint32_t nanosec;
  };
  struct Uint64Nanosec
  {
    int32_t sec;
    uint64_t nanosec;
  };
  struct UnsignedSec
  {
    uint32_t sec;
    uint32_t nanosec;
  };
  struct SignedNanosec
  {
    int32_t sec;
    int32_t nanosec;
  };
  struct ConstMembers
  {
    const int32_t sec = 0;
    const uint32_t nanosec = 0;
  };
  struct OnlySec
  {
    int32_t sec;
  };
  // Accessors returning by value cannot be written to.
  class ValueAccessors
  {
  public:
    int32_t sec() const { return 0; }
    uint32_t nanosec() const { return 0; }
  };

  template <class M>
  constexpr bool converts_both_ways()
  {
    return std::is_convertible<M, lwrcl::Time>::value && std::is_convertible<lwrcl::Time, M>::value &&
           std::is_constructible<lwrcl::Time, const M &>::value;
  }
  template <class M>
  constexpr bool converts_neither_way()
  {
    return !std::is_convertible<M, lwrcl::Time>::value && !std::is_convertible<lwrcl::Time, M>::value &&
           !std::is_constructible<lwrcl::Time, const M &>::value &&
           !std::is_constructible<M, const lwrcl::Time &>::value &&
           !std::is_constructible<lwrcl::Time, const M &, lwrcl::Clock::ClockType>::value;
  }

  static_assert(converts_both_ways<FieldStamp>(), "public int32 sec / uint32 nanosec");
  static_assert(converts_both_ways<AccessorStamp>(), "fastddsgen / rtiddsgen accessors");
  static_assert(std::is_constructible<lwrcl::Time, const FieldStamp &, lwrcl::Clock::ClockType>::value,
                "rclcpp::Time(msg, clock_type)");
  static_assert(!std::is_constructible<lwrcl::Time, const FieldStamp &, int>::value,
                "the second argument must be a clock type");

  static_assert(converts_neither_way<builtin_interfaces::msg::Duration>(), "Duration is not a Time");
  // As rclcpp::Duration: implicit conversions from and to builtin_interfaces::msg::Duration.
  static_assert(std::is_convertible<builtin_interfaces::msg::Duration, lwrcl::Duration>::value,
                "rclcpp::Duration from a Duration message");
  static_assert(std::is_convertible<lwrcl::Duration, builtin_interfaces::msg::Duration>::value,
                "rclcpp::Duration to a Duration message");
  static_assert(!std::is_convertible<FieldStamp, lwrcl::Duration>::value, "a Time message is not a Duration");
  static_assert(converts_neither_way<PointerNanosec>(), "double sec / pointer nanosec");
  static_assert(converts_neither_way<DoubleSec>(), "floating-point sec");
  static_assert(converts_neither_way<Int64Sec>(), "64-bit sec");
  static_assert(converts_neither_way<Uint64Nanosec>(), "64-bit nanosec");
  static_assert(converts_neither_way<UnsignedSec>(), "unsigned sec");
  static_assert(converts_neither_way<SignedNanosec>(), "signed nanosec");
  static_assert(converts_neither_way<ConstMembers>(), "const members cannot be written");
  static_assert(converts_neither_way<OnlySec>(), "both members are required");
  static_assert(converts_neither_way<ValueAccessors>(), "accessors must return references");
  static_assert(!std::is_convertible<lwrcl::Time, int64_t>::value, "no conversion to integers");
  static_assert(!std::is_convertible<lwrcl::Time, lwrcl::Duration>::value, "Time is not a Duration");

  // Overloads that take Time or Duration still resolve with a message argument.
  inline int overload(const lwrcl::Time &) { return 1; }
  inline int overload(const lwrcl::Duration &) { return 2; }
  inline int message_overload(const FieldStamp &) { return 1; }
  inline int message_overload(const builtin_interfaces::msg::Duration &) { return 2; }
} // namespace stamp_test

TEST(TimeTest, FieldStampRoundTrip) {
  stamp_test::FieldStamp stamp = rclcpp::Time(12, 345000000u);
  EXPECT_EQ(stamp.sec, 12);
  EXPECT_EQ(stamp.nanosec, 345000000u);
  rclcpp::Time t = stamp;
  EXPECT_EQ(t.nanoseconds(), 12345000000LL);
  EXPECT_EQ(rclcpp::Time(stamp), t);
  EXPECT_EQ(rclcpp::Time(stamp, RCL_ROS_TIME), t);
  EXPECT_EQ(rclcpp::Time(stamp, lwrcl::Clock::ClockType::SYSTEM_TIME).nanoseconds(), t.nanoseconds());
  // As rclcpp: times of different clock types do not compare.
  EXPECT_THROW((void)(rclcpp::Time(stamp, lwrcl::Clock::ClockType::SYSTEM_TIME) == t), std::runtime_error);
  EXPECT_EQ(stamp_test::overload(stamp), 1);
  // A Time argument picks the Time message overload, never the Duration message one.
  EXPECT_EQ(stamp_test::message_overload(t), 1);
  // A stamp converts to a ROS-time Time, (sec, nanosec) defaults to system time (as rclcpp).
  EXPECT_DOUBLE_EQ((rclcpp::Time(13, 345000000u, RCL_ROS_TIME) - stamp).seconds(), 1.0);
  EXPECT_TRUE(rclcpp::Time(13, 0u, RCL_ROS_TIME) > stamp);
}

TEST(TimeTest, AccessorStampRoundTrip) {
  stamp_test::AccessorStamp stamp = rclcpp::Time(7, 5u);
  EXPECT_EQ(stamp.sec(), 7);
  EXPECT_EQ(stamp.nanosec(), 5u);
  const stamp_test::AccessorStamp &cref = stamp;
  EXPECT_EQ(rclcpp::Time(cref).nanoseconds(), 7000000005LL);
  EXPECT_EQ(rclcpp::Time(cref, RCL_STEADY_TIME).nanoseconds(), 7000000005LL);
}

TEST(TimeTest, StampNegativeFloors) {
  stamp_test::FieldStamp stamp = rclcpp::Time(-1500000000LL);
  EXPECT_EQ(stamp.sec, -2);
  EXPECT_EQ(stamp.nanosec, 500000000u);
  // As rclcpp: a stamp with negative seconds is not a valid rclcpp::Time.
  EXPECT_THROW(rclcpp::Time{stamp}, std::runtime_error);
  stamp = rclcpp::Time(-2000000000LL);
  EXPECT_EQ(stamp.sec, -2);
  EXPECT_EQ(stamp.nanosec, 0u);
}

TEST(TimeTest, StampSaturates) {
  stamp_test::FieldStamp max_stamp = rclcpp::Time::max();
  EXPECT_EQ(max_stamp.sec, std::numeric_limits<int32_t>::max());
  EXPECT_EQ(max_stamp.nanosec, 999999999u);
  stamp_test::FieldStamp min_stamp = rclcpp::Time(std::numeric_limits<int64_t>::min());
  EXPECT_EQ(min_stamp.sec, std::numeric_limits<int32_t>::min());
  EXPECT_EQ(min_stamp.nanosec, 0u);
  // The last representable stamp converts exactly.
  stamp_test::FieldStamp last = rclcpp::Time(std::numeric_limits<int32_t>::max(), 999999999u);
  EXPECT_EQ(last.sec, std::numeric_limits<int32_t>::max());
  EXPECT_EQ(last.nanosec, 999999999u);
  EXPECT_EQ(rclcpp::Time(last).nanoseconds(),
            static_cast<int64_t>(std::numeric_limits<int32_t>::max()) * 1000000000LL + 999999999LL);
}

#if __has_include("builtin_interfaces/msg/time.hpp") && __has_include("std_msgs/msg/header.hpp")
#include "builtin_interfaces/msg/time.hpp"
#include "std_msgs/msg/header.hpp"

static_assert(std::is_same<decltype(std::declval<rclcpp::Node &>().now()), rclcpp::Time>::value,
              "Node::now() returns rclcpp::Time");
static_assert(stamp_test::converts_both_ways<builtin_interfaces::msg::Time>(),
              "msg.header.stamp = now(); rclcpp::Time t = msg.header.stamp;");
static_assert(std::is_constructible<rclcpp::Time, const builtin_interfaces::msg::Time &, decltype(RCL_ROS_TIME)>::value,
              "rclcpp::Time(msg.header.stamp, RCL_ROS_TIME)");
static_assert(stamp_test::converts_neither_way<std_msgs::msg::Header>(), "only time messages convert");

TEST(TimeTest, MessageStampRoundTrip) {
  std_msgs::msg::Header header;
  header.stamp = rclcpp::Time(12, 345000000u);
  EXPECT_EQ(lwrcl::detail::time_message_sec(header.stamp), 12);
  EXPECT_EQ(lwrcl::detail::time_message_nanosec(header.stamp), 345000000);

  rclcpp::Time copied = header.stamp;
  EXPECT_EQ(copied.nanoseconds(), 12345000000LL);
  EXPECT_EQ(rclcpp::Time(header.stamp), copied);
  EXPECT_EQ(rclcpp::Time(header.stamp, RCL_ROS_TIME), copied);

  builtin_interfaces::msg::Time stamp = rclcpp::Time(13, 345000000u);
  EXPECT_DOUBLE_EQ((rclcpp::Time(stamp) - rclcpp::Time(header.stamp)).seconds(), 1.0);
  EXPECT_DOUBLE_EQ((rclcpp::Time(stamp) - header.stamp).seconds(), 1.0);
}

TEST(TimeTest, MessageStampNegative) {
  builtin_interfaces::msg::Time stamp = rclcpp::Time(-1500000000LL);
  EXPECT_EQ(lwrcl::detail::time_message_sec(stamp), -2);
  EXPECT_EQ(lwrcl::detail::time_message_nanosec(stamp), 500000000);
  // As rclcpp: a message with negative seconds is not a valid rclcpp::Time.
  EXPECT_THROW(rclcpp::Time{stamp}, std::runtime_error);
}

TEST(TimeTest, ClockStampToMessage) {
  lwrcl::Clock clock(lwrcl::Clock::ClockType::SYSTEM_TIME);
  std_msgs::msg::Header header;
  header.stamp = clock.now();
  EXPECT_GT(lwrcl::detail::time_message_sec(header.stamp), 0);
  EXPECT_LT(lwrcl::detail::time_message_nanosec(header.stamp), 1000000000);
}
#endif
