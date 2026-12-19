// rclcpp::wait_for_message: the next message on a topic, a timeout, and the node not being spun meanwhile.
#include <atomic>
#include <thread>

#include "conformance.hpp"
#include "rclcpp/wait_for_message.hpp"
#include "std_msgs/msg/int32.hpp"

int main(int argc, char **argv)
{
  using namespace std::chrono_literals;
  rclcpp::init(argc, argv);
  const auto suffix = conformance::unique_suffix();
  const std::string topic = "wait_for_message_" + suffix;
  auto node = std::make_shared<rclcpp::Node>("wait_for_message_" + suffix);
  auto writer = std::make_shared<rclcpp::Node>("wait_for_message_writer_" + suffix);
  auto publisher = writer->create_publisher<std_msgs::msg::Int32>(topic, 10);
  std::atomic<int> ticks{0};
  auto timer = node->create_wall_timer(1ms, [&] { ++ticks; });  // must not run while waiting

  conformance::section("timeout");
  std_msgs::msg::Int32 out;
  const auto start = std::chrono::steady_clock::now();
  CHECK(!rclcpp::wait_for_message(out, node, topic + "_silent", 200ms));
  CHECK(std::chrono::steady_clock::now() - start >= 190ms);

  conformance::section("message");
  std::atomic<bool> stop{false};
  std::thread feeder([&] {
    std_msgs::msg::Int32 msg;
    msg.data = 42;
    while (!stop) { publisher->publish(msg); std::this_thread::sleep_for(20ms); }
  });
  CHECK(rclcpp::wait_for_message(out, node, topic, 5s));
  CHECK(out.data == 42);
  stop = true;
  feeder.join();
  CHECK(ticks == 0);

  rclcpp::shutdown();
  return conformance::finish();
}
