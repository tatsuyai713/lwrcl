// A component library for test_node_interfaces (loaded with ComponentManager::create_component_factory).
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "std_msgs/msg/int32.hpp"

namespace test_components
{
class Counter : public rclcpp::Node
{
public:
  explicit Counter(const rclcpp::NodeOptions &options) : Node("dl_counter", options)
  {
    pub_ = create_publisher<std_msgs::msg::Int32>("dl_count", 10);
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] {
      std_msgs::msg::Int32 msg;
      msg.data = ++count_;
      pub_->publish(msg);
    });
  }

private:
  int count_ = 0;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace test_components

RCLCPP_COMPONENTS_REGISTER_NODE(test_components::Counter)
