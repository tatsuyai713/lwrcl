/**
 * @file test_sim_time.cpp
 * @brief Test: simulation time (use_sim_time + /clock)
 *
 * Covers: use_sim_time parameter (default, NodeOptions override, set_parameter,
 *         "--ros-args -p"), Clock::ros_time_is_active, now() following /clock,
 *         ROS-time timers and Rate driven by simulation time, switching back
 *         to system time.
 */
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

using namespace std::chrono_literals;

namespace
{
  constexpr int64_t kSecond = 1000000000LL;

  rosgraph_msgs::msg::Clock make_clock(int64_t ns)
  {
    rosgraph_msgs::msg::Clock msg;
    msg.clock.sec = static_cast<int32_t>(ns / kSecond);
    msg.clock.nanosec = static_cast<uint32_t>(ns % kSecond);
    return msg;
  }

  rclcpp::NodeOptions sim_time_options()
  {
    return rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)});
  }

  // Publishes /clock until the node's clock reports `ns` (discovery can drop
  // the first samples), then returns whether it got there.
  template <typename PublisherPtr>
  bool publish_until_seen(
      const PublisherPtr &pub,
      const rclcpp::Clock::SharedPtr &clock, int64_t ns,
      std::chrono::milliseconds timeout = 5000ms)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline)
    {
      pub->publish(make_clock(ns));
      if (clock->now().nanoseconds() == ns) return true;
      std::this_thread::sleep_for(20ms);
    }
    return clock->now().nanoseconds() == ns;
  }

  bool is_system_time(const rclcpp::Time &t)
  {
    const int64_t sys = std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::system_clock::now().time_since_epoch())
                            .count();
    const int64_t diff = sys - t.nanoseconds();
    return diff >= 0 && diff < 5 * kSecond;
  }
} // namespace

class SimTimeTest : public ::testing::Test
{
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

TEST_F(SimTimeTest, DefaultIsSystemTime)
{
  auto node = rclcpp::Node::make_shared("sim_time_default");
  ASSERT_TRUE(node->has_parameter("use_sim_time"));
  bool use_sim_time = true;
  ASSERT_TRUE(node->get_parameter("use_sim_time", use_sim_time));
  EXPECT_FALSE(use_sim_time);
  EXPECT_EQ(node->get_clock()->get_clock_type(), RCL_ROS_TIME);
  EXPECT_FALSE(node->get_clock()->ros_time_is_active());
  EXPECT_TRUE(is_system_time(node->now()));
}

TEST_F(SimTimeTest, ClockFollowsTopic)
{
  auto node = rclcpp::Node::make_shared("sim_time_follow", sim_time_options());
  auto clock = node->get_clock();
  EXPECT_TRUE(clock->ros_time_is_active());
  // Like rclcpp, simulation time reads zero until the first /clock message.
  EXPECT_EQ(node->now().nanoseconds(), 0);
  EXPECT_FALSE(clock->started());

  auto pub_node = rclcpp::Node::make_shared("sim_time_follow_pub");
  auto pub = pub_node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);

  ASSERT_TRUE(publish_until_seen(pub, clock, 42 * kSecond + 500));
  EXPECT_TRUE(clock->started());
  ASSERT_TRUE(publish_until_seen(pub, clock, 100 * kSecond + 7));
  EXPECT_EQ(node->now().nanoseconds(), 100 * kSecond + 7);
}

TEST_F(SimTimeTest, TimerRunsOnSimulationTime)
{
  auto node = rclcpp::Node::make_shared("sim_time_timer", sim_time_options());
  auto clock = node->get_clock();
  auto pub_node = rclcpp::Node::make_shared("sim_time_timer_pub");
  auto pub = pub_node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
  ASSERT_TRUE(publish_until_seen(pub, clock, 10 * kSecond));

  std::atomic<int> fired{0};
  // 1 s of simulation time; the wall clock never gets anywhere near that.
  auto timer = node->create_timer(1s, [&fired]() { fired++; });
  std::thread spin_thread([&node]() { rclcpp::spin(node); });

  // Simulation time stands still: the timer must not fire.
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(fired.load(), 0);

  // Run simulation time 3.05 s ahead in 50 ms steps, ~10x faster than wall time.
  int64_t sim_ns = 10 * kSecond;
  for (int i = 0; i < 61; ++i)
  {
    sim_ns += 50 * 1000000LL;
    pub->publish(make_clock(sim_ns));
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_TRUE(publish_until_seen(pub, clock, sim_ns));
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (fired.load() < 3 && std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(10ms);
  }

  node->stop_spin();
  spin_thread.join();

  EXPECT_EQ(fired.load(), 3);
}

TEST_F(SimTimeTest, WallTimerIgnoresSimulationTime)
{
  auto node = rclcpp::Node::make_shared("sim_time_wall_timer", sim_time_options());
  std::atomic<int> fired{0};
  auto timer = node->create_wall_timer(50ms, [&fired]() { fired++; });
  std::thread spin_thread([&node]() { rclcpp::spin(node); });

  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (fired.load() < 3 && std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(10ms);
  }
  node->stop_spin();
  spin_thread.join();
  EXPECT_GE(fired.load(), 3);
}

TEST_F(SimTimeTest, RateSleepsOnSimulationTime)
{
  auto node = rclcpp::Node::make_shared("sim_time_rate", sim_time_options());
  auto clock = node->get_clock();
  auto pub_node = rclcpp::Node::make_shared("sim_time_rate_pub");
  auto pub = pub_node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
  ASSERT_TRUE(publish_until_seen(pub, clock, 5 * kSecond));

  rclcpp::Rate rate(1.0, clock); // 1 s of simulation time per cycle
  std::atomic<bool> woke{false};
  std::thread sleeper([&]() {
    rate.sleep();
    woke = true;
  });

  // The node is never spun: /clock must still be processed (clock thread).
  std::this_thread::sleep_for(200ms);
  EXPECT_FALSE(woke.load());

  pub->publish(make_clock(6 * kSecond + 1));
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  int64_t step = 6 * kSecond + 1;
  while (!woke.load() && std::chrono::steady_clock::now() < deadline)
  {
    pub->publish(make_clock(step));
    std::this_thread::sleep_for(20ms);
  }
  sleeper.join();
  EXPECT_TRUE(woke.load());
}

TEST_F(SimTimeTest, SetParameterSwitchesClock)
{
  auto node = rclcpp::Node::make_shared("sim_time_switch");
  auto clock = node->get_clock();
  EXPECT_FALSE(clock->ros_time_is_active());

  node->set_parameter(rclcpp::Parameter("use_sim_time", true));
  EXPECT_TRUE(clock->ros_time_is_active());
  EXPECT_EQ(node->now().nanoseconds(), 0);

  auto pub_node = rclcpp::Node::make_shared("sim_time_switch_pub");
  auto pub = pub_node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
  ASSERT_TRUE(publish_until_seen(pub, clock, 77 * kSecond));

  node->set_parameter(rclcpp::Parameter("use_sim_time", false));
  EXPECT_FALSE(clock->ros_time_is_active());
  EXPECT_TRUE(is_system_time(node->now()));
}

TEST_F(SimTimeTest, CommandLineParameter)
{
  const char *argv[] = {"test_sim_time", "--ros-args", "-p", "use_sim_time:=true"};
  rclcpp::init(4, const_cast<char **>(argv));

  auto node = rclcpp::Node::make_shared("sim_time_cli");
  bool use_sim_time = false;
  ASSERT_TRUE(node->get_parameter("use_sim_time", use_sim_time));
  EXPECT_TRUE(use_sim_time);
  EXPECT_TRUE(node->get_clock()->ros_time_is_active());

  // Remove the process-wide override again.
  {
    std::lock_guard<std::mutex> lock(lwrcl::node_parameters_mutex);
    lwrcl::node_parameters.erase("/**");
  }
}
