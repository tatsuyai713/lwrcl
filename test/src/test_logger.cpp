/**
 * @file test_logger.cpp
 * @brief Test: Logger, RCLCPP_INFO / WARN / ERROR macros
 *
 * Covers: Logger construction, log calls, macro invocations (no crash)
 */
#include <gtest/gtest.h>

#include <atomic>
#include <limits>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"

class LoggerTest : public ::testing::Test {
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

TEST_F(LoggerTest, LoggerFromNode) {
  auto node = rclcpp::Node::make_shared("log_test");
  auto logger = node->get_logger();

  // These should not crash
  RCLCPP_DEBUG(logger, "debug %d", 1);
  RCLCPP_INFO(logger, "info %s", "hello");
  RCLCPP_WARN(logger, "warn %.2f", 3.14);
  RCLCPP_ERROR(logger, "error %s %d", "code", 42);

  SUCCEED();
}

TEST_F(LoggerTest, FreeLogFunction) {
  // Free log function
  lwrcl::log(lwrcl::INFO, "Free log test %d", 123);
  SUCCEED();
}

// The printf argument check is compile-time only: enabled lines evaluate each argument once.
TEST_F(LoggerTest, EnabledArgumentsEvaluatedOnce) {
  auto logger = rclcpp::get_logger("log_test.once");
  int i = 0;
  RCLCPP_INFO(logger, "value %d", i++);
  EXPECT_EQ(i, 1);
  RCLCPP_WARN_ONCE(logger, "once %d", i++);
  EXPECT_EQ(i, 2);
  RCLCPP_DEBUG(logger, "disabled %d", i++);
  EXPECT_EQ(i, 2);
}

// A clock that jumps back (simulation reset) does not silence a THROTTLE line until it catches up.
TEST_F(LoggerTest, ThrottleRecoversFromBackwardClockJump) {
  std::atomic<int64_t> last{std::numeric_limits<int64_t>::min()};
  const int64_t s = 1000000000LL;
  EXPECT_TRUE(rclcpp::detail::should_log_throttled(last, 100 * s, 1000));
  EXPECT_FALSE(rclcpp::detail::should_log_throttled(last, 100 * s + s / 2, 1000));
  EXPECT_TRUE(rclcpp::detail::should_log_throttled(last, 5 * s, 1000));   // jumped back
  EXPECT_FALSE(rclcpp::detail::should_log_throttled(last, 5 * s + s / 2, 1000));
  EXPECT_TRUE(rclcpp::detail::should_log_throttled(last, 6 * s + 1, 1000));
}

// Loggers that cache their level see the last set_level() even while other threads log.
TEST_F(LoggerTest, LevelChangesWhileLogging) {
  auto logger = rclcpp::get_logger("log_test.race");
  std::atomic<bool> stop{false};
  std::vector<std::thread> threads;
  for (int t = 0; t < 4; ++t)
  {
    threads.emplace_back([&] {
      auto mine = rclcpp::get_logger("log_test.race");
      while (!stop.load()) (void)mine.is_enabled_for(lwrcl::INFO);
    });
  }
  for (int k = 0; k < 2000; ++k)
  {
    logger.set_level(k % 2 ? rclcpp::Logger::Level::Debug : rclcpp::Logger::Level::Error);
  }
  logger.set_level(rclcpp::Logger::Level::Error);
  stop = true;
  for (auto &t : threads) t.join();
  EXPECT_FALSE(logger.is_enabled_for(lwrcl::INFO));
  EXPECT_TRUE(logger.is_enabled_for(lwrcl::ERROR));
  EXPECT_EQ(logger.get_effective_level(), rclcpp::Logger::Level::Error);
  logger.set_level(rclcpp::Logger::Level::Unset);
}

// get_logger() returns the node's logger without building it again.
TEST_F(LoggerTest, NodeLoggerIsStable) {
  auto node = rclcpp::Node::make_shared("log_stable", "/ns");
  EXPECT_TRUE(node->get_logger() == node->get_logger());
  EXPECT_STREQ(node->get_logger().get_name(), "ns.log_stable");
  EXPECT_EQ(node->get_logger().get_name(), node->get_logger().get_name());
}
