// rclcpp::Time / Duration / Clock / TimeSource and use_sim_time (workstream N).
#include "conformance.hpp"

#include <atomic>
#include <limits>

#include "builtin_interfaces/msg/time.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "rclcpp/time_source.hpp"

using namespace std::chrono_literals;

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  const std::string suffix = conformance::unique_suffix();

  conformance::section("Duration");
  rclcpp::Duration d(1, 500000000);
  CHECK(d.nanoseconds() == 1500000000LL);
  CHECK(d.seconds() == 1.5);
  CHECK(rclcpp::Duration::from_seconds(0.25).nanoseconds() == 250000000LL);
  CHECK(rclcpp::Duration::from_nanoseconds(7).nanoseconds() == 7);
  CHECK(rclcpp::Duration(2s) == rclcpp::Duration(2, 0));
  CHECK(rclcpp::Duration(std::chrono::milliseconds(3)).nanoseconds() == 3000000);
  CHECK(d.to_chrono<std::chrono::milliseconds>() == std::chrono::milliseconds(1500));
  CHECK((d * 2.0).nanoseconds() == 3000000000LL);
  rclcpp::Duration scaled = d;
  scaled *= 2.0;
  CHECK(scaled == rclcpp::Duration(3, 0));
  CHECK((d + d) == rclcpp::Duration(3, 0));
  CHECK((d - d).nanoseconds() == 0);
  rclcpp::Duration acc(0, 0);
  acc += d;
  acc -= rclcpp::Duration(0, 500000000);
  CHECK(acc == rclcpp::Duration(1, 0));
  CHECK(rclcpp::Duration::max() == rclcpp::Duration(std::numeric_limits<int32_t>::max(), 999999999));
  CHECK(d < rclcpp::Duration(2, 0));
  CHECK(d >= rclcpp::Duration(1, 0));
  CHECK_THROWS(rclcpp::Duration::max() + rclcpp::Duration::max() * 1e9, std::overflow_error);
  CHECK_THROWS(rclcpp::Duration::max() * 1e10, std::overflow_error);
  CHECK_THROWS(d * std::numeric_limits<double>::infinity(), std::runtime_error);
  auto rmw = d.to_rmw_time();
  CHECK(rmw.sec == 1);
  CHECK(rmw.nsec == 500000000);
  CHECK(rclcpp::Duration::from_rmw_time(rmw) == d);
  CHECK_THROWS(rclcpp::Duration(-1, 0).to_rmw_time(), std::runtime_error);
  builtin_interfaces::msg::Duration dmsg = d;
  CHECK(dmsg.sec == 1);
  CHECK(dmsg.nanosec == 500000000u);
  CHECK(rclcpp::Duration(dmsg) == d);

  conformance::section("Time");
  rclcpp::Time t(5, 250000000, RCL_ROS_TIME);
  CHECK(t.nanoseconds() == 5250000000LL);
  CHECK(t.get_clock_type() == RCL_ROS_TIME);
  CHECK(rclcpp::Time().get_clock_type() == RCL_SYSTEM_TIME);
  CHECK(rclcpp::Time(10).nanoseconds() == 10);
  CHECK((t + d).nanoseconds() == 6750000000LL);
  CHECK((t - d).nanoseconds() == 3750000000LL);
  CHECK((t - rclcpp::Time(5, 0, RCL_ROS_TIME)) == rclcpp::Duration(0, 250000000));
  rclcpp::Time t2 = t;
  t2 += d;
  t2 -= d;
  CHECK(t2 == t);
  CHECK(t < t + d);
  CHECK(rclcpp::Time::max(RCL_ROS_TIME) == rclcpp::Time(std::numeric_limits<int32_t>::max(), 999999999, RCL_ROS_TIME));
  CHECK_THROWS(t == rclcpp::Time(5, 250000000, RCL_SYSTEM_TIME), std::runtime_error);
  CHECK_THROWS(t < rclcpp::Time(5, 0, RCL_STEADY_TIME), std::runtime_error);
  CHECK_THROWS(t - rclcpp::Time(5, 0, RCL_SYSTEM_TIME), std::runtime_error);
  CHECK_THROWS(rclcpp::Time(-1, 0), std::runtime_error);
  CHECK_THROWS(rclcpp::Time(std::numeric_limits<int64_t>::max()) + rclcpp::Duration(1, 0), std::overflow_error);
  builtin_interfaces::msg::Time stamp = t;
  CHECK(stamp.sec == 5);
  CHECK(stamp.nanosec == 250000000u);
  CHECK(rclcpp::Time(stamp) == t);
  CHECK(rclcpp::Time(stamp).get_clock_type() == RCL_ROS_TIME);
  builtin_interfaces::msg::Time later = stamp + rclcpp::Duration(1, 0);
  CHECK(later.sec == 6);
  builtin_interfaces::msg::Time negative;
  negative.sec = -1;
  CHECK_THROWS(rclcpp::Time(negative), std::runtime_error);

  conformance::section("Clock");
  auto system = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
  CHECK(system->get_clock_type() == RCL_SYSTEM_TIME);
  CHECK(system->now().get_clock_type() == RCL_SYSTEM_TIME);
  CHECK(system->started());
  CHECK(system->wait_until_started());
  rclcpp::Clock steady(RCL_STEADY_TIME);
  const auto before = steady.now();
  CHECK(steady.sleep_for(rclcpp::Duration(0, 20000000)));
  CHECK((steady.now() - before).nanoseconds() >= 20000000);
  CHECK(steady.sleep_until(steady.now() + rclcpp::Duration(0, 1000000)));
  rclcpp::Clock::ConstSharedPtr const_clock = system;
  CHECK(const_clock != nullptr);

  conformance::section("use_sim_time, jump callbacks, TimeSource");
  auto node = std::make_shared<rclcpp::Node>(
      "time_node_" + suffix, rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)}));
  auto clock = node->get_clock();
  CHECK(clock->get_clock_type() == RCL_ROS_TIME);
  CHECK(clock->ros_time_is_active());
  CHECK(!clock->started());
  CHECK(!clock->wait_until_started(rclcpp::Duration(0, 50000000)));
  std::atomic<int> pre{0}, post{0};
  std::atomic<int64_t> last_delta{0};
  rcl_jump_threshold_t threshold;
  threshold.on_clock_change = true;
  threshold.min_forward.nanoseconds = 1;
  threshold.min_backward.nanoseconds = -1;
  auto handler = clock->create_jump_callback([&] { ++pre; },
                                             [&](const rcl_time_jump_t &jump) {
                                               ++post;
                                               last_delta = jump.delta.nanoseconds;
                                             },
                                             threshold);
  CHECK(handler != nullptr);
  auto attached = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  rclcpp::TimeSource source;
  source.attachNode(node);
  source.attachClock(attached);
  CHECK_THROWS(source.attachClock(std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME)), std::invalid_argument);
  auto helper = std::make_shared<rclcpp::Node>("time_pub_" + suffix);
  auto clock_pub = helper->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
  rosgraph_msgs::msg::Clock msg;
  msg.clock.sec = 100;
  msg.clock.nanosec = 0;
  const bool got = conformance::spin_until(node, [&] {
    clock_pub->publish(msg);
    rclcpp::spin_some(helper);
    return clock->now().nanoseconds() == 100000000000LL;
  });
  CHECK(got);
  CHECK(clock->started());
  CHECK(clock->wait_until_started(rclcpp::Duration(1, 0)));
  CHECK(conformance::spin_until(node, [&] { return post.load() >= 1; }));
  CHECK(pre.load() >= 1);
  CHECK(last_delta.load() == 100000000000LL);
  CHECK(conformance::spin_until(node, [&] { return attached->now().nanoseconds() == 100000000000LL; }));
  msg.clock.sec = 50;
  CHECK(conformance::spin_until(node, [&] {
    clock_pub->publish(msg);
    rclcpp::spin_some(helper);
    return clock->now().nanoseconds() == 50000000000LL;
  }));
  CHECK(conformance::spin_until(node, [&] { return last_delta.load() == -50000000000LL; }));
  source.detachClock(attached);
  handler.reset();

  rclcpp::shutdown();
  return conformance::finish();
}
