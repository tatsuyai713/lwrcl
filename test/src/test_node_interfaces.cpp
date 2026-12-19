/**
 * @file test_node_interfaces.cpp
 * @brief Test: node interfaces, sub-nodes, rclcpp_components and the graph API beyond the
 *        conformance programs
 *
 * Covers: a component library loaded with ComponentManager (dlopen) and spun in an executor;
 *         sub-node entities and callback groups run by the parent's MultiThreadedExecutor;
 *         LifecycleNode added to an executor through its base interface;
 *         wait_for_graph_change woken by another node's publisher.
 */
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/component_manager.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/int32.hpp"

using namespace std::chrono_literals;
using Int32 = std_msgs::msg::Int32;

namespace
{
std::string suffix()
{
  return std::to_string(std::chrono::steady_clock::now().time_since_epoch().count() % 1000000000);
}

template <class Pred>
bool spin_until(rclcpp::Executor &exec, Pred pred, std::chrono::milliseconds timeout = 5000ms)
{
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (!pred() && std::chrono::steady_clock::now() < end)
  {
    exec.spin_some(50ms);
    std::this_thread::sleep_for(5ms);
  }
  return pred();
}
} // namespace

class NodeInterfacesTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

#ifdef LWRCL_TEST_COMPONENT_LIB
TEST_F(NodeInterfacesTest, ComponentLibraryLoadedAndSpun)
{
  const std::string ns = "/dl_" + suffix();
  auto exec = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  auto manager = std::make_shared<rclcpp_components::ComponentManager>(exec, "dl_manager");

  char dir_template[] = "/tmp/lwrcl-comp-XXXXXX";
  const std::string prefix = ::mkdtemp(dir_template);
  const std::string index = prefix + "/share/ament_index/resource_index/rclcpp_components";
  ASSERT_EQ(std::system(("mkdir -p " + index).c_str()), 0);
  std::ofstream(index + "/test_components") << "test_components::Counter;" << LWRCL_TEST_COMPONENT_LIB << "\n";
  ::setenv("AMENT_PREFIX_PATH", prefix.c_str(), 1);

  auto resources = manager->get_component_resources("test_components");
  ASSERT_EQ(resources.size(), 1u);
  auto factory = manager->create_component_factory(resources[0]);
  ASSERT_NE(factory, nullptr);
  EXPECT_EQ(manager->create_component_factory({"test_components::Missing", LWRCL_TEST_COMPONENT_LIB}), nullptr);

  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=" + ns, "-r", "dl_count:=dl_remapped"});
  auto wrapper = factory->create_node_instance(options);
  auto base = wrapper.get_node_base_interface();
  EXPECT_EQ(base->get_fully_qualified_name(), ns + "/dl_counter");

  auto listener = std::make_shared<rclcpp::Node>("dl_listener", ns);
  std::atomic<int> last{0};
  auto sub = listener->create_subscription<Int32>("dl_remapped", 10, [&](Int32::ConstSharedPtr m) { last = m->data; });
  exec->add_node(base);
  exec->add_node(listener);
  EXPECT_TRUE(spin_until(*exec, [&] { return last.load() >= 3; }));
  exec->remove_node(base);
  exec->remove_node(listener);
  ::unsetenv("AMENT_PREFIX_PATH");
  std::system(("rm -rf " + prefix).c_str());
}
#endif

TEST_F(NodeInterfacesTest, SubNodeEntitiesRunOnParentExecutor)
{
  const std::string s = suffix();
  auto parent = std::make_shared<rclcpp::Node>("sub_parent_" + s, "/sub_" + s);
  auto child = parent->create_sub_node("child");
  auto group = child->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  EXPECT_TRUE(parent->get_node_base_interface()->callback_group_in_node(group));

  std::atomic<int> timer_runs{0}, received{0};
  auto timer = child->create_wall_timer(10ms, [&] { ++timer_runs; }, group);
  auto pub = child->create_publisher<Int32>("data", 10);
  EXPECT_EQ(std::string(pub->get_topic_name()), "/sub_" + s + "/child/data");
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = group;
  auto sub = child->create_subscription<Int32>("data", 10, [&](Int32::ConstSharedPtr) { ++received; }, sub_options);

  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
  exec.add_node(parent);
  EXPECT_TRUE(spin_until(exec, [&] {
    pub->publish(Int32());
    return timer_runs.load() >= 3 && received.load() >= 3;
  }));
  exec.remove_node(parent);
}

TEST_F(NodeInterfacesTest, LifecycleNodeThroughBaseInterface)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("lc_base_" + suffix());
  std::atomic<int> runs{0};
  auto timer = node->create_wall_timer(10ms, [&] { ++runs; });
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node->get_node_base_interface());
  EXPECT_TRUE(spin_until(exec, [&] { return runs.load() >= 3; }));
  exec.remove_node(node->get_node_base_interface());
}

TEST_F(NodeInterfacesTest, GraphChangeWakesWaiter)
{
  const std::string s = suffix();
  auto watcher = std::make_shared<rclcpp::Node>("graph_watch_" + s);
  auto other = std::make_shared<rclcpp::Node>("graph_other_" + s);
  auto event = watcher->get_graph_event();
  std::thread creator([&] {
    std::this_thread::sleep_for(200ms);
    auto pub = other->create_publisher<Int32>("/graph_change_" + s, 10);
    std::this_thread::sleep_for(2s);
  });
  const auto start = std::chrono::steady_clock::now();
  bool seen = false;
  while (!seen && std::chrono::steady_clock::now() - start < 3s)
  {
    watcher->wait_for_graph_change(event, 500ms);
    seen = event->check_and_clear() && watcher->count_publishers("/graph_change_" + s) == 1;
  }
  creator.join();
  EXPECT_TRUE(seen);
}
