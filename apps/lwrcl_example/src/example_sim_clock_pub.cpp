// Publishes simulation time on /clock, like a simulator or `ros2 bag play --clock`.
//
//   example_sim_clock_pub [speed]      (default speed: 10 = ten times real time)
//
// Simulation time starts at 0 and advances by 10 ms per message.
#include <cstdlib>

#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"

using namespace std::chrono_literals;

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);

  double speed = 10.0;
  if (argc > 1 && argv[1][0] != '-')
  {
    speed = std::atof(argv[1]);
    if (speed <= 0.0) speed = 10.0;
  }

  auto node = rclcpp::Node::make_shared("sim_clock_publisher");
  auto publisher = node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());

  const int64_t step_ns = 10 * 1000 * 1000; // 10 ms of simulation time per message
  int64_t sim_ns = 0;
  const auto wall_period = std::chrono::nanoseconds(static_cast<int64_t>(step_ns / speed));

  RCLCPP_INFO(node->get_logger(), "Publishing /clock at %.1fx real time", speed);
  auto timer = node->create_wall_timer(wall_period, [&]() {
    sim_ns += step_ns;
    rosgraph_msgs::msg::Clock msg;
    msg.clock.sec = static_cast<int32_t>(sim_ns / 1000000000LL);
    msg.clock.nanosec = static_cast<uint32_t>(sim_ns % 1000000000LL);
    publisher->publish(msg);
  });

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
