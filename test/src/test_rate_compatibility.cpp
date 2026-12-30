#include <gtest/gtest.h>
#include <chrono>
#include <limits>
#include <future>
#include <thread>

#include "rclcpp/rate.hpp"
#include "rclcpp/qos.hpp"

namespace
{
using namespace std::chrono_literals;

TEST(RateCompatibility, WallRateUsesRateInterface)
{
  rclcpp::Rate::SharedPtr rate = rclcpp::WallRate::make_shared(10.0);
  rclcpp::RateBase::SharedPtr base = rate;
  base->reset();
  EXPECT_TRUE(base->is_steady());
  EXPECT_EQ(base->get_type(), RCL_STEADY_TIME);
  EXPECT_EQ(rate->period(), 100ms);
}

struct MillisecondClock
{
  using duration = std::chrono::milliseconds;
  using time_point = std::chrono::time_point<MillisecondClock, duration>;
  static constexpr bool is_steady = false;
  static inline duration ticks{0};
  static time_point now() { return time_point(ticks); }
};

TEST(RateCompatibility, GenericRateSupportsCoarseClocksAndRecoversFromOverrun)
{
  MillisecondClock::ticks = 0ms;
  auto rate = rclcpp::GenericRate<MillisecondClock>::make_shared(1500us);
  rclcpp::RateBase &base = *rate;
  MillisecondClock::ticks = 10ms;
  EXPECT_FALSE(base.sleep());
  MillisecondClock::ticks = 12ms;
  EXPECT_FALSE(base.sleep());
  MillisecondClock::ticks = 0ms;
  EXPECT_TRUE(base.sleep());
  MillisecondClock::ticks = 3ms;
  EXPECT_FALSE(base.sleep());
}

struct NanosecondClock
{
  using duration = std::chrono::nanoseconds;
  using time_point = std::chrono::time_point<NanosecondClock, duration>;
  static constexpr bool is_steady = false;
  static inline duration ticks = duration::min();
  static time_point now() { return time_point(ticks); }
};

TEST(RateCompatibility, DeadlineAtNegativeTimeBoundary)
{
  NanosecondClock::ticks = NanosecondClock::duration::min();
  rclcpp::GenericRate<NanosecondClock> rate(1ns);
  NanosecondClock::ticks += 1ns;
  EXPECT_FALSE(rate.sleep());
}

TEST(RateCompatibility, ChecksOverflow)
{
  MillisecondClock::ticks = 1ms;
  rclcpp::GenericRate<MillisecondClock> rate(std::chrono::nanoseconds::max());
  EXPECT_THROW(rate.sleep(), std::overflow_error);
  EXPECT_THROW((void)rmw_time_t(std::chrono::seconds::max()), std::overflow_error);
}

#if LWRCL_HAS_CLOCK_OVERRIDE && defined(LWRCL_TEST_CORE_ONLY)
TEST(RateCompatibility, SwitchingToSimulationInterruptsSleep)
{
  auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  rclcpp::Rate rate(1s, clock);
  auto sleeper = std::async(std::launch::async, [&] { return rate.sleep(); });
  EXPECT_EQ(sleeper.wait_for(20ms), std::future_status::timeout);
  clock->enable_ros_time_override();
  EXPECT_EQ(sleeper.wait_for(500ms), std::future_status::ready);
  clock->disable_ros_time_override();
  EXPECT_FALSE(sleeper.get());
}

TEST(RateCompatibility, StartupTimeoutIsShorterThanPollInterval)
{
  rclcpp::Clock clock(RCL_ROS_TIME);
  clock.enable_ros_time_override();
  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(clock.wait_until_started(2ms, 1s));
  EXPECT_LT(std::chrono::steady_clock::now() - start, 500ms);
  clock.set_ros_time_override(rclcpp::Time(1, RCL_ROS_TIME));
  EXPECT_TRUE(clock.wait_until_started(std::chrono::nanoseconds::max()));
}

TEST(RateCompatibility, SaturatesJumpBeyondDurationRange)
{
  rclcpp::Clock clock(RCL_ROS_TIME);
  clock.enable_ros_time_override();
  rcl_jump_threshold_t threshold{};
  threshold.min_forward.nanoseconds = 1;
  threshold.min_backward.nanoseconds = -1;
  int64_t delta = 0;
  auto handler = clock.create_jump_callback(nullptr,
      [&](const rcl_time_jump_t &jump) { delta = jump.delta.nanoseconds; }, threshold);
  clock.set_ros_time_override(rclcpp::Time(INT64_MIN, RCL_ROS_TIME));
  clock.set_ros_time_override(rclcpp::Time(INT64_MAX, RCL_ROS_TIME));
  EXPECT_EQ(delta, INT64_MAX);
  clock.set_ros_time_override(rclcpp::Time(INT64_MIN, RCL_ROS_TIME));
  EXPECT_EQ(delta, INT64_MIN);
  clock.disable_ros_time_override();
}
#endif
} // namespace
