#include <gtest/gtest.h>
#include "timer.hpp"

namespace
{
using namespace std::chrono_literals;

#if LWRCL_HAS_CLOCK_OVERRIDE
TEST(TimerLimits, KeepsPhaseAcrossExtremeSimulatedTimeJumps)
{
  using namespace lwrcl;
  Clock clock(Clock::ClockType::ROS_TIME);
  clock.enable_ros_time_override();
  auto set = [&](int64_t ns) { clock.set_ros_time_override(Time(ns, Clock::ClockType::ROS_TIME)); };
  set(100);
  int calls = 0;
  TimerBase timer(Duration(10ns), [&] { ++calls; }, nullptr, clock);
  set(INT64_MIN);
  EXPECT_EQ(timer.time_until_trigger(), 10ns);
  EXPECT_FALSE(timer.execute_if_ready());
  set(INT64_MIN + 11);
  EXPECT_TRUE(timer.execute_if_ready());
  EXPECT_EQ(timer.time_until_trigger(), 9ns);
  set(INT64_MAX - 100);
  EXPECT_TRUE(timer.execute_if_ready());
  EXPECT_EQ(timer.time_until_trigger(), 5ns);
  EXPECT_EQ(calls, 2);
}
#endif

TEST(TimerLimits, ManualCallbackGroupRestrictsDispatch)
{
  using namespace lwrcl;
  int calls = 0;
  auto mutex = std::make_shared<std::mutex>();
  TimerBase timer(Duration(0ns), [&] { ++calls; }, mutex, Clock::ClockType::STEADY_TIME);
  auto group = std::make_shared<CallbackGroup>(CallbackGroupType::MutuallyExclusive, false);
  timer.lwrcl_bind_callback_group(group, mutex);
  EXPECT_FALSE(timer.execute_if_ready());
  int executor;
  group->lwrcl_set_owner(&executor);
  detail::DispatchScope scope(&executor, false, true);
  EXPECT_TRUE(timer.execute_if_ready());
  EXPECT_EQ(calls, 1);
}

TEST(TimerLimits, SubscriptionCallbackLeavesDueTimerPending)
{
  using namespace lwrcl;
  auto mutex = std::make_shared<std::mutex>();
  int calls = 0;
  TimerBase timer(Duration(0ns), [&] { ++calls; }, mutex, RCL_STEADY_TIME);
  {
    std::lock_guard<std::mutex> lock(*mutex);
    detail::DdsCallbackScope subscription(mutex.get());
    EXPECT_FALSE(timer.execute_if_ready());
    timer.execute_callback();
    EXPECT_EQ(calls, 0);
  }
  EXPECT_TRUE(timer.execute_if_ready());
  EXPECT_EQ(calls, 1);
}

TEST(TimerLimits, NestedCallbacksOnlySkipHeldMutexes)
{
  using namespace lwrcl;
  auto first = std::make_shared<std::mutex>();
  auto second = std::make_shared<std::mutex>();
  int calls = 0;
  TimerBase sibling(Duration(0ns), [&] { ++calls; }, first, RCL_STEADY_TIME);
  TimerBase independent(Duration(0ns), [&] {
    EXPECT_TRUE(detail::DdsCallbackScope::holds(first.get()));
    EXPECT_TRUE(detail::DdsCallbackScope::holds(second.get()));
    EXPECT_FALSE(sibling.execute_if_ready());
  }, second, RCL_STEADY_TIME);
  TimerBase outer(Duration(0ns), [&] {
    EXPECT_TRUE(detail::DdsCallbackScope::holds(first.get()));
    EXPECT_FALSE(sibling.execute_if_ready());
    EXPECT_TRUE(independent.execute_if_ready());
    EXPECT_FALSE(detail::DdsCallbackScope::holds(second.get()));
  }, first, RCL_STEADY_TIME);
  EXPECT_TRUE(outer.execute_if_ready());
  EXPECT_FALSE(detail::DdsCallbackScope::holds(first.get()));
  EXPECT_EQ(calls, 0);
  EXPECT_TRUE(sibling.execute_if_ready());
  EXPECT_EQ(calls, 1);
}
} // namespace
