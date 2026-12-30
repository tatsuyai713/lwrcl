#include <chrono>
#include <cstdio>
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  std::shared_ptr<rclcpp::Node> node = rclcpp::Node::make_shared("lwrcl_example_waitset");

  auto publisher_ptr = node->create_publisher<sensor_msgs::msg::Image>("TESTTopic1", 10);
  if (!publisher_ptr) {
    std::cerr << "Error: Failed to create a publisher." << std::endl;
    return 1;
  }

  auto subscription_ptr = node->create_subscription<sensor_msgs::msg::Image>(
    "TESTTopic2",
    10,
    [](sensor_msgs::msg::Image::SharedPtr) {
      // no-op
    }
  );
  if (!subscription_ptr) {
    std::cerr << "Error: Failed to create a subscription." << std::endl;
    return 1;
  }

  rclcpp::WallRate rate(std::chrono::milliseconds(100));

  uint8_t data_value = 0;

  auto last_time = std::chrono::steady_clock::now();

  rclcpp::WaitSet wait_set({{subscription_ptr}});

  while (rclcpp::ok()) {
    const auto now = std::chrono::steady_clock::now();
    RCLCPP_INFO(node->get_logger(), "Number of publishers: %zu, interval: %.9f s",
                static_cast<size_t>(subscription_ptr->get_publisher_count()),
                std::chrono::duration<double>(now - last_time).count());
    last_time = now;

    sensor_msgs::msg::Image pub_message;
    pub_message.header.stamp = node->get_clock()->now();
    pub_message.header.frame_id = "TEST";
    // Keep the serialized image below the 2048-byte zenoh-pico frame limit.
    pub_message.height = 32;
    pub_message.width = 32;
    pub_message.encoding = "mono8";
    pub_message.is_bigendian = false;
    pub_message.step = pub_message.width;
    pub_message.data.assign(pub_message.step * pub_message.height, data_value);

    publisher_ptr->publish(pub_message);

    auto wait_result = wait_set.wait(rate.period());
    if (wait_result.kind() == rclcpp::WaitResultKind::Ready) {
      sensor_msgs::msg::Image received_msg;
      rclcpp::MessageInfo info;
      if (subscription_ptr->take(received_msg, info)) {
        RCLCPP_INFO(node->get_logger(),
          "Received Image data via WaitSet: width=%u height=%u encoding=%s",
          received_msg.width,
          received_msg.height,
          received_msg.encoding.c_str());
      }
    } else if (wait_result.kind() == rclcpp::WaitResultKind::Timeout) {
      RCLCPP_WARN(node->get_logger(), "WaitSet timed out, no data received in one publish period.");
    }

    RCLCPP_INFO(node->get_logger(),
      "Publishing: '%s'", pub_message.encoding.c_str());

    data_value++;
    rate.sleep();
  }

  rclcpp::shutdown();
  return 0;
}
