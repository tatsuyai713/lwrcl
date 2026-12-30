#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

void myCallbackFunction(sensor_msgs::msg::Image::SharedPtr message, rclcpp::Logger logger)
{
  if (message == nullptr)
  {
    std::cerr << "Error: Received null message in callback." << std::endl;
    return;
  }
  // Print the received image data
  RCLCPP_INFO(logger, "Received Image data: Width: %u, Height: %u, Encoding: %s", message->width, message->height, message->encoding.c_str());
}

void myTimerFunction(rclcpp::Clock::SharedPtr clock, uint8_t data_value, rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_ptr)
{
  if (publisher_ptr == nullptr)
  {
    std::cerr << "Error: Invalid publisher pointer." << std::endl;
    return;
  }

  // Simulate sending data periodically
  auto my_message = std::make_shared<sensor_msgs::msg::Image>();
  my_message->header.stamp = clock->now();
  my_message->header.frame_id = "TEST";
  // Keep the serialized image below the 2048-byte zenoh-pico frame limit.
  my_message->height = 32;
  my_message->width = 32;
  my_message->encoding = "mono8";
  my_message->is_bigendian = false;
  my_message->step = my_message->width;
  my_message->data.assign(my_message->step * my_message->height, data_value);

  std::cout << "Publishing Image data: Sec: " << my_message->header.stamp.sec << ", Nsec: " << my_message->header.stamp.nanosec << std::endl;
  std::cout << "Height: " << my_message->height << ", Width: " << my_message->width << ", Encoding: " << my_message->encoding << std::endl;

  // Publish the message
  publisher_ptr->publish(my_message);
}

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);

  // Create a node with domain ID 0
  std::shared_ptr<rclcpp::Node> node = rclcpp::Node::make_shared("lwrcl_example");

  // Create a publisher with default QoS settings
  auto publisher_ptr = node->create_publisher<sensor_msgs::msg::Image>("TESTTopic2", 10);
  if (publisher_ptr == nullptr)
  {
    std::cerr << "Error: Failed to create a publisher." << std::endl;
    return 1;
  }

  // Create a subscription with default QoS settings
  auto subscriber_ptr = node->create_subscription<sensor_msgs::msg::Image>("TESTTopic1", 10, std::bind(myCallbackFunction, std::placeholders::_1, node->get_logger()));
  if (subscriber_ptr == nullptr)
  {
    std::cerr << "Error: Failed to create a subscription." << std::endl;
    return 1;
  }

  auto timer_ptr = node->create_wall_timer(std::chrono::milliseconds(100),
      [clock = node->get_clock(), publisher_ptr, value = uint8_t{0}]() mutable {
        myTimerFunction(clock, value++, publisher_ptr);
      });

  if (timer_ptr == nullptr)
  {
    std::cerr << "Error: Failed to create a timer." << std::endl;
    return 1;
  }

  // Spin the node to handle incoming messages
  rclcpp::spin(node);
  rclcpp::shutdown();

  return 0;
}
