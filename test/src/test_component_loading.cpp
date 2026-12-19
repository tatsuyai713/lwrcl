#include <gtest/gtest.h>
#include "rclcpp_components/component_manager.hpp"
#include "std_msgs/msg/int32.hpp"

TEST(ComponentLoading, LoadsAndSpinsCounter)
{
  using namespace std::chrono_literals;
  rclcpp::init(0, nullptr);
  struct Shutdown { ~Shutdown() { rclcpp::shutdown(); } } shutdown;
  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  rclcpp_components::ComponentManager manager(executor, "component_manager");
  auto factory = manager.create_component_factory({"test_components::Counter", LWRCL_TEST_COMPONENT_LIB});
  ASSERT_NE(factory, nullptr);
  auto component = factory->create_node_instance(rclcpp::NodeOptions());
  auto base = component.get_node_base_interface();
  auto listener = std::make_shared<rclcpp::Node>("component_listener");
  std::atomic<int> last{0};
  auto sub = listener->create_subscription<std_msgs::msg::Int32>("dl_count", 10,
      [&](std::shared_ptr<std_msgs::msg::Int32> msg) { last = msg->data; });
  executor->add_node(base);
  executor->add_node(listener);
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (last.load() < 3 && std::chrono::steady_clock::now() < deadline)
  {
    executor->spin_some();
    std::this_thread::sleep_for(5ms);
  }
  executor->remove_node(listener);
  executor->remove_node(base);
  EXPECT_GE(last.load(), 3);
}
