#include <gtest/gtest.h>

#include <chrono>
#include <limits>

#include "rclcpp/duration.hpp"

namespace
{
using rclcpp::Duration;
constexpr auto min_ns = std::numeric_limits<int64_t>::min();
constexpr auto max_ns = std::numeric_limits<int64_t>::max();

TEST(DurationLimits, ScalesTowardZero)
{
  EXPECT_EQ((Duration(3) * 0.5).nanoseconds(), 1);
  EXPECT_EQ((Duration(-3) * 0.5).nanoseconds(), -1);
  EXPECT_EQ((Duration(1) * -0.5).nanoseconds(), 0);
}

TEST(DurationLimits, PreservesIntegerLimits)
{
  EXPECT_EQ((Duration(max_ns) * 1.0).nanoseconds(), max_ns);
  EXPECT_EQ((Duration(max_ns) * -1.0).nanoseconds(), -max_ns);
  EXPECT_EQ((Duration(min_ns) * 1.0).nanoseconds(), min_ns);
  EXPECT_THROW(-Duration(min_ns), std::overflow_error);
  EXPECT_THROW(Duration(min_ns) * -1.0, std::overflow_error);
  EXPECT_THROW(Duration(max_ns) * 2.0, std::overflow_error);
  EXPECT_THROW(Duration(min_ns) * 2.0, std::underflow_error);
}

TEST(DurationLimits, RejectsInvalidConversions)
{
  EXPECT_THROW(Duration::from_seconds(std::numeric_limits<double>::quiet_NaN()), std::runtime_error);
  EXPECT_THROW(Duration::from_seconds(1e10), std::overflow_error);
  EXPECT_THROW(Duration::from_seconds(-1e10), std::underflow_error);
  EXPECT_THROW(Duration(std::chrono::duration<double>(1e10)), std::overflow_error);
  EXPECT_EQ(Duration::from_seconds(-0.25).nanoseconds(), -250000000);
}

TEST(DurationLimits, ChecksIntegerChronoConversions)
{
  using UnsignedNs = std::chrono::duration<uint64_t, std::nano>;
  using Thirds = std::chrono::duration<int64_t, std::ratio<1, 3>>;
  EXPECT_THROW((void)Duration(std::chrono::seconds::max()), std::overflow_error);
  EXPECT_THROW((void)Duration(std::chrono::seconds::min()), std::underflow_error);
  EXPECT_THROW((void)Duration(UnsignedNs::max()), std::overflow_error);
  EXPECT_EQ(Duration(std::chrono::nanoseconds::max()).nanoseconds(), max_ns);
  EXPECT_EQ(Duration(std::chrono::nanoseconds::min()).nanoseconds(), min_ns);
  EXPECT_EQ(Duration(Thirds(12000000000LL)).nanoseconds(), 4000000000000000000LL);
}

TEST(DurationLimits, CopiesRclDuration)
{
  const rcl_duration_t raw{-42};
  EXPECT_EQ(rclcpp::Duration(raw).nanoseconds(), -42);
}
} // namespace
