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
#include <future>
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

TEST_F(ExecutorFeaturesTest, SpinOnceRotatesAcrossAlwaysReadyTimers)
{
  auto node = rclcpp::Node::make_shared("spin_one_timer");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  int a = 0, b = 0;
  auto first = node->create_wall_timer(0ns, [&] { ++a; });
  auto second = node->create_wall_timer(0ns, [&] { ++b; });
  executor.spin_once(0ns);
  EXPECT_EQ(a + b, 1);
  executor.spin_once(0ns);
  EXPECT_EQ(a, 1);
  EXPECT_EQ(b, 1);
  executor.spin_some();
  EXPECT_EQ(a, 2);
  EXPECT_EQ(b, 2);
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

TEST_F(ExecutorFeaturesTest, ZeroTimeoutDispatchesReadyWork)
{
  struct DerivedNode : rclcpp::Node
  {
    DerivedNode() : Node("future_poll") {}
  };
  auto node = std::make_shared<DerivedNode>();
  std::promise<void> first, second;
  int calls = 0;
  auto callback = [&] {
    if (++calls == 1) first.set_value();
    else if (calls == 2) second.set_value();
  };
  auto timer = node->create_wall_timer(0ns, callback);
  auto other = node->create_wall_timer(0ns, callback);
  EXPECT_EQ(rclcpp::spin_until_future_complete(node, first.get_future(), 0ns), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(calls, 1);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  EXPECT_EQ(executor.spin_until_future_complete(second.get_future(), 0ns), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(calls, 2);
  executor.remove_node(node);
  rclcpp::Node::SharedPtr base = node;
  std::promise<void> pending;
  EXPECT_EQ(rclcpp::spin_until_future_complete(base, pending.get_future(), 0ns), rclcpp::FutureReturnCode::TIMEOUT);
  EXPECT_EQ(calls, 3);
}

TEST_F(ExecutorFeaturesTest, CancelDuringSpinOnceDoesNotSkipNextSpin)
{
  auto node = rclcpp::Node::make_shared("cancel_once");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  int calls = 0;
  auto timer = node->create_wall_timer(0ns, [&] {
    if (++calls == 1) executor.cancel();
  });
  executor.spin_once(0ns);
  executor.spin_some();
  EXPECT_EQ(calls, 2);
}

TEST_F(ExecutorFeaturesTest, ClearWhileSpinningSingleNode)
{
  auto node = rclcpp::Node::make_shared("clear_single");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  int calls = 0;
  auto timer = node->create_wall_timer(1ms, [&] {
    ++calls;
    executor.clear();
  });
  auto done = std::async(std::launch::async, [&] { executor.spin(); });
  if (done.wait_for(2s) != std::future_status::ready)
  {
    node->shutdown();
    ADD_FAILURE() << "spin() did not return after removing its last node";
  }
  done.get();
  EXPECT_EQ(calls, 1);
}

TEST_F(ExecutorFeaturesTest, ClosedNodesDoNotRestartSpinLoops)
{
  auto a = rclcpp::Node::make_shared("closed_a");
  auto b = rclcpp::Node::make_shared("closed_b");
  rclcpp::executors::SingleThreadedExecutor single;
  rclcpp::executors::MultiThreadedExecutor multi(rclcpp::ExecutorOptions(), 2);
  single.add_node(a);
  single.add_node(b);
  a->shutdown();
  b->shutdown();
  auto check = [](auto &executor) {
    auto done = std::async(std::launch::async, [&] { executor.spin(); });
    EXPECT_EQ(done.wait_for(2s), std::future_status::ready);
    executor.cancel();
    done.get();
  };
  check(single);
  single.clear();
  multi.add_node(a);
  check(multi);
}

TEST_F(ExecutorFeaturesTest, FreeTimerUsesManualCallbackGroup)
{
  auto node = rclcpp::Node::make_shared("manual_timer");
  auto base = node->get_node_base_interface();
  auto timers = node->get_node_timers_interface();
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  int calls = 0;
  auto timer = rclcpp::create_wall_timer(0ns, [&] { ++calls; }, group, base.get(), timers.get());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.spin_node_some(base);
  EXPECT_EQ(calls, 0);
  executor.add_callback_group(group, base);
  executor.spin_some();
  EXPECT_EQ(calls, 1);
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

// Native supports typed topics only.
#ifndef LWRCL_NATIVE_RUNTIME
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
#endif

#ifdef LWRCL_NATIVE_RUNTIME
TEST_F(ExecutorFeaturesTest, NativeServiceLifetimeAndShutdown)
{
  using SetBool = std_srvs::srv::SetBool;
  auto node = rclcpp::Node::make_shared("rpc_lifetime");
  auto client = node->create_client<SetBool>("controlled");
  auto server = node->create_service<SetBool>("controlled",
      [](std::shared_ptr<SetBool::Request>, std::shared_ptr<SetBool::Response>) {
        ADD_FAILURE() << "callback ran after service removal";
      });
  ASSERT_TRUE(client->service_is_ready());
  auto pending = client->async_send_request(std::make_shared<SetBool::Request>());
  server.reset();
  EXPECT_FALSE(client->service_is_ready());
  rclcpp::spin_some(node);
  EXPECT_TRUE(client->remove_pending_request(pending));
  auto done = std::async(std::launch::async, [client] { return client->wait_for_service(5s); });
  rclcpp::shutdown();
  EXPECT_EQ(done.wait_for(1s), std::future_status::ready);
  EXPECT_FALSE(done.get());
}
#endif
