/**
 * @file test_lifecycle.cpp
 * @brief Test: rclcpp_lifecycle on LWRCL beyond the conformance program
 *
 * Covers: LifecycleNode spun by a MultiThreadedExecutor while its change_state service is called,
 *         a transition triggered from a timer callback of the node, custom managed entities
 *         (add_managed_entity), is_manageable_node.
 */
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/type_traits/is_manageable_node.hpp"
#include "lifecycle_msgs/srv/change_state.hpp"
#include "std_msgs/msg/int32.hpp"

using namespace std::chrono_literals;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace
{
std::string suffix()
{
  return std::to_string(std::chrono::steady_clock::now().time_since_epoch().count() % 1000000000);
}

class Entity : public rclcpp_lifecycle::SimpleManagedEntity
{
};

class WithEntity : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit WithEntity(const std::string &name) : LifecycleNode(name, rclcpp::NodeOptions(), false)
  {
    entity = std::make_shared<Entity>();
    add_managed_entity(entity);
    add_timer_handle(create_wall_timer(1s, [] {}));
  }
  std::shared_ptr<Entity> entity;
};
} // namespace

class LifecycleTest : public ::testing::Test
{
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override
  {
    if (rclcpp::ok()) rclcpp::shutdown();
  }
};

TEST_F(LifecycleTest, Traits)
{
  static_assert(is_manageable_node<rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Int32>>::value, "");
  static_assert(!is_manageable_node<rclcpp::Node>::value, "");
  SUCCEED();
}

TEST_F(LifecycleTest, ManagedEntity)
{
  auto node = std::make_shared<WithEntity>("lc_entity_" + suffix());
  EXPECT_FALSE(node->entity->is_activated());
  node->configure();
  EXPECT_EQ(node->activate().id(), 3);
  EXPECT_TRUE(node->entity->is_activated());
  EXPECT_EQ(node->deactivate().id(), 2);
  EXPECT_FALSE(node->entity->is_activated());
}

TEST_F(LifecycleTest, TransitionFromTimerCallback)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("lc_timer_" + suffix());
  std::atomic<int> state{0};
  auto timer = node->create_wall_timer(5ms, [&] {
    if (node->get_current_state().id() == 1) node->configure();
    state = node->get_current_state().id();
  });
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (state != 2 && std::chrono::steady_clock::now() < deadline)
  {
    rclcpp::spin_some(node->get_node_base_interface());
    std::this_thread::sleep_for(2ms);
  }
  EXPECT_EQ(state.load(), 2);
}

TEST_F(LifecycleTest, ServicesWithMultiThreadedExecutor)
{
  const std::string name = "lc_mt_" + suffix();
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(name);
  std::atomic<int> activations{0};
  node->register_on_activate([&](const rclcpp_lifecycle::State &state) {
    ++activations;
    return node->rclcpp_lifecycle::LifecycleNode::on_activate(state);
  });
  auto client_node = std::make_shared<rclcpp::Node>("lc_mt_client_" + suffix());
  auto change = client_node->create_client<lifecycle_msgs::srv::ChangeState>("/" + name + "/change_state");
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
  exec.add_node(node->get_node_base_interface());
  std::thread spinner([&] { exec.spin(); });
  ASSERT_TRUE(change->wait_for_service(5s));
  for (const char *label : {"configure", "activate", "deactivate", "activate"})
  {
    auto request = std::make_shared<lifecycle_msgs::srv::ChangeState::Request>();
    request->transition.label = label;
    auto future = change->async_send_request(request);
    ASSERT_EQ(rclcpp::spin_until_future_complete(client_node, future, 5s), rclcpp::FutureReturnCode::SUCCESS);
    EXPECT_TRUE(future.get()->success) << label;
  }
  EXPECT_EQ(node->get_current_state().id(), 3);
  EXPECT_EQ(activations.load(), 2);
  exec.cancel();
  spinner.join();
}
