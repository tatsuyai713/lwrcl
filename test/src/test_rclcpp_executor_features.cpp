/**
 * @file test_rclcpp_executor_features.cpp
 * @brief rclcpp executor, callback group, WaitSet, client future and generic topic features (Zenoh)
 *
 * Covers: MultiThreadedExecutor with Reentrant / MutuallyExclusive groups, Executor::spin_once
 * timeout, rclcpp::WaitSet with GuardCondition, Client::async_send_request returning
 * FutureAndRequestId, create_generic_publisher / create_generic_subscription and SerializedMessage
 * subscription callbacks.
 */
#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"

using namespace std::chrono_literals;

class ExecutorFeaturesTest : public ::testing::Test
{
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

namespace
{
// Highest number of callbacks of one group seen running at the same time.
int max_overlap(rclcpp::CallbackGroupType type)
{
  auto node = rclcpp::Node::make_shared("overlap_node");
  auto group = node->create_callback_group(type);
  std::atomic<int> running{0}, peak{0}, calls{0};
  auto body = [&] {
    const int now = ++running;
    int seen = peak.load();
    while (now > seen && !peak.compare_exchange_weak(seen, now)) {}
    std::this_thread::sleep_for(30ms);
    --running;
    ++calls;
  };
  auto t1 = node->create_wall_timer(5ms, body, group);
  auto t2 = node->create_wall_timer(5ms, body, group);
  auto t3 = node->create_wall_timer(5ms, body, group);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  std::thread spinner([&] { executor.spin(); });
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (calls < 12 && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(10ms);
  executor.cancel();
  spinner.join();
  return peak.load();
}
}  // namespace

TEST_F(ExecutorFeaturesTest, ReentrantGroupRunsInParallel)
{
  EXPECT_GE(max_overlap(rclcpp::CallbackGroupType::Reentrant), 2);
}

TEST_F(ExecutorFeaturesTest, MutuallyExclusiveGroupNeverOverlaps)
{
  EXPECT_EQ(max_overlap(rclcpp::CallbackGroupType::MutuallyExclusive), 1);
}

TEST_F(ExecutorFeaturesTest, SpinOnceHonoursTimeout)
{
  auto node = rclcpp::Node::make_shared("spin_once_node");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  EXPECT_THROW(executor.add_node(node), std::runtime_error);
  const auto start = std::chrono::steady_clock::now();
  executor.spin_once(100ms);
  const auto elapsed = std::chrono::steady_clock::now() - start;
  EXPECT_GE(elapsed, 80ms);
  EXPECT_LT(elapsed, 2s);
  EXPECT_FALSE(executor.is_spinning());
}

TEST_F(ExecutorFeaturesTest, WaitSetGuardCondition)
{
  auto guard = std::make_shared<rclcpp::GuardCondition>();
  rclcpp::WaitSet wait_set;
  EXPECT_EQ(wait_set.wait(10ms).kind(), rclcpp::WaitResultKind::Empty);
  wait_set.add_guard_condition(guard);
  EXPECT_EQ(wait_set.wait(50ms).kind(), rclcpp::WaitResultKind::Timeout);
  std::thread trigger([&] {
    std::this_thread::sleep_for(20ms);
    guard->trigger();
  });
  EXPECT_EQ(wait_set.wait(5s).kind(), rclcpp::WaitResultKind::Ready);
  trigger.join();
}

TEST_F(ExecutorFeaturesTest, ClientFutureAndRequestId)
{
  using SetBool = std_srvs::srv::SetBool;
  auto node = rclcpp::Node::make_shared("future_node");
  auto service = node->create_service<SetBool>(
      "future_service", [](const std::shared_ptr<SetBool::Request> request, std::shared_ptr<SetBool::Response> response) {
        response->success = request->data;
      });
  auto client = node->create_client<SetBool>("future_service");
  ASSERT_TRUE(client->wait_for_service(5s));
  auto request = std::make_shared<SetBool::Request>();
  request->data = true;
  auto future = client->async_send_request(request);
  EXPECT_GE(future.request_id, 0);
  ASSERT_EQ(rclcpp::spin_until_future_complete(node, future, 5s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_TRUE(future.get()->success);
  EXPECT_EQ(client->prune_pending_requests(), 0u);
}

TEST_F(ExecutorFeaturesTest, GenericTopics)
{
  auto node = rclcpp::Node::make_shared("generic_node");
  std::mutex mutex;
  std::string generic_text, serialized_text;
  auto decode = [](const rclcpp::SerializedMessage &serialized) {
    rclcpp::Serialization<std_msgs::msg::String> serialization;
    std_msgs::msg::String out;
    serialization.deserialize_message(&serialized, &out);
    return out.data;
  };
  auto generic_sub = node->create_generic_subscription(
      "generic_topic", "std_msgs/msg/String", rclcpp::QoS(10),
      [&](std::shared_ptr<const rclcpp::SerializedMessage> msg) {
        std::lock_guard<std::mutex> lock(mutex);
        generic_text = decode(*msg);
      });
  auto serialized_sub = node->create_subscription<std_msgs::msg::String>(
      "generic_topic", 10, [&](std::shared_ptr<const rclcpp::SerializedMessage> msg) {
        std::lock_guard<std::mutex> lock(mutex);
        serialized_text = decode(*msg);
      });
  auto generic_pub = node->create_generic_publisher("generic_topic", "std_msgs/msg/String", rclcpp::QoS(10));
  rclcpp::Serialization<std_msgs::msg::String> serialization;
  std_msgs::msg::String msg;
  msg.data = "generic";
  rclcpp::SerializedMessage serialized;
  serialization.serialize_message(&msg, &serialized);
  bool received = false;
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (!received && std::chrono::steady_clock::now() < deadline)
  {
    generic_pub->publish(serialized);
    for (int i = 0; i < 10 && !received; ++i)
    {
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(5ms);
      std::lock_guard<std::mutex> lock(mutex);
      received = generic_text == "generic" && serialized_text == "generic";
    }
  }
  EXPECT_TRUE(received);
}
