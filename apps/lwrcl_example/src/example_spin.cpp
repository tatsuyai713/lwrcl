#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

// Callback function for handling received messages
void myCallbackFunction(sensor_msgs::msg::Image::SharedPtr message)
{
  if (message == nullptr)
  {
    std::cerr << "Error: Received null message in callback." << std::endl;
    return;
  }
  // Print the received image data
  std::cout << "Received Image data: ";
  std::cout << "Sec: " << message->header.stamp.sec << ", ";
  std::cout << "Nanosec: " << message->header.stamp.nanosec << ", ";
  std::cout << "Width: " << message->width << ", ";
  std::cout << "Height: " << message->height << ", ";
  std::cout << "Encoding: " << message->encoding << std::endl;
}

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);

  // Create a node with domain ID 0
  std::shared_ptr<rclcpp::Node> node = rclcpp::Node::make_shared("lwrcl_example");

  // Create a publisher with default QoS settings
  auto publisher_ptr = node->create_publisher<sensor_msgs::msg::Image>("TESTTopic1", 10);
  if (publisher_ptr == nullptr)
  {
    std::cerr << "Error: Failed to create a publisher." << std::endl;
    return 1;
  }

  // Create a subscription with default QoS settings
  auto subscriber_ptr = node->create_subscription<sensor_msgs::msg::Image>("TESTTopic2", 10, myCallbackFunction);
  if (subscriber_ptr == nullptr)
  {
    std::cerr << "Error: Failed to create a subscription." << std::endl;
    return 1;
  }

  uint8_t data_value = 0;
  rclcpp::WallRate rate(rclcpp::Duration(std::chrono::milliseconds(100))); // Set rate to 100 milliseconds

  auto last_time = std::chrono::steady_clock::now();

  // Main application loop
  while (rclcpp::ok())
  {
    // Check the number of publishers
    const auto now = std::chrono::steady_clock::now();
    RCLCPP_INFO(node->get_logger(), "Number of publishers: %zu, interval: %.9f s",
                static_cast<size_t>(subscriber_ptr->get_publisher_count()),
                std::chrono::duration<double>(now - last_time).count());
    last_time = now;

    // Simulate sending data periodically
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

    // Publish the data
    publisher_ptr->publish(pub_message);

    // Handle incoming messages
    rclcpp::spin_some(node);

    RCLCPP_INFO(node->get_logger(), "Publishing: '%s'", pub_message.encoding.c_str());

    data_value++;
    rate.sleep();
  }
  rclcpp::shutdown();

  return 0;
}
