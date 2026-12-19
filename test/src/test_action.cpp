/**
 * @file test_action.cpp
 * @brief Test: rclcpp_action server/client and deferred service responses.
 *
 * Covers: Service deferred response (callback(request_header, request) + send_response),
 *         rclcpp_action::create_server / create_client, goal accept/reject, feedback, result,
 *         cancel, get_result while the goal runs.
 * The action type is put together here from the generated flat classes, as the data-types generator
 * does (add_interface_umbrellas.sh), so the test also runs with headers generated before that.
 */
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "action_msgs/srv/cancel_goal.hpp"
#include "example_interfaces/action/fibonacci.hpp"
#include "std_srvs/srv/trigger.hpp"

#ifdef LWRCL_FAST_DDS_HEADER_HPP_
LWRCL_FASTDDS_REGISTER_ACTION(example_interfaces::action::Fibonacci);
#endif

using namespace std::chrono_literals;

namespace test_action
{
namespace ei = example_interfaces::action;
struct CancelGoal
{
  using Request = action_msgs::srv::CancelGoal_Request;
  using Response = action_msgs::srv::CancelGoal_Response;
};
struct SendGoal
{
  using Request = ei::Fibonacci_SendGoal_Request;
  using Response = ei::Fibonacci_SendGoal_Response;
};
struct GetResult
{
  using Request = ei::Fibonacci_GetResult_Request;
  using Response = ei::Fibonacci_GetResult_Response;
};
struct Fibonacci
{
  using Goal = ei::Fibonacci_Goal;
  using Result = ei::Fibonacci_Result;
  using Feedback = ei::Fibonacci_Feedback;
  struct Impl
  {
    using SendGoalService = SendGoal;
    using GetResultService = GetResult;
    using FeedbackMessage = ei::Fibonacci_FeedbackMessage;
    using CancelGoalService = CancelGoal;
    using GoalStatusMessage = action_msgs::msg::GoalStatusArray;
  };
};
} // namespace test_action

using Fibonacci = test_action::Fibonacci;
using ServerHandle = rclcpp_action::ServerGoalHandle<Fibonacci>;
using ClientHandle = rclcpp_action::ClientGoalHandle<Fibonacci>;

class ActionTest : public ::testing::Test
{
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override
  {
    if (rclcpp::ok()) rclcpp::shutdown();
  }
  static std::string suffix() { return std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()); }
  static rclcpp::Node::SharedPtr client_for(const rclcpp::Node::SharedPtr &server)
  {
#ifdef LWRCL_BACKEND_VSOMEIP
    // SOME/IP registers a single handler per method and application.
    return std::make_shared<rclcpp::Node>("action_client_" + suffix());
#else
    return server;
#endif
  }
  template <typename Pred>
  static bool spin_until(const rclcpp::Node::SharedPtr &node, Pred pred, std::chrono::milliseconds timeout = 5000ms)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end)
    {
      rclcpp::spin_some(node);
      if (pred()) return true;
      std::this_thread::sleep_for(2ms);
    }
    return pred();
  }
  template <typename F>
  static bool ready(const F &f) { return f.valid() && f.wait_for(0s) == std::future_status::ready; }
};

TEST_F(ActionTest, DeferredServiceResponse)
{
  auto node = std::make_shared<rclcpp::Node>("deferred_service_" + suffix());
  const std::string name = "deferred_" + suffix();
  std::mutex mutex;
  std::shared_ptr<rmw_request_id_t> pending;
  auto service = node->create_service<std_srvs::srv::Trigger>(
      name, [&](std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<std_srvs::srv::Trigger::Request>) {
        std::lock_guard<std::mutex> lock(mutex);
        pending = header;
      });
  auto client_node = client_for(node);
  auto client = client_node->create_client<std_srvs::srv::Trigger>(name);
  ASSERT_TRUE(client->wait_for_service(5s));
  auto future = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_TRUE(spin_until(node, [&] { std::lock_guard<std::mutex> lock(mutex); return pending != nullptr; }));
  EXPECT_FALSE(spin_until(node, [&] { return ready(future); }, 200ms));  // no reply yet
  std_srvs::srv::Trigger::Response response;
  response.success = true;
  response.message = "later";
  service->send_response(*pending, response);
  ASSERT_TRUE(spin_until(node, [&] { return ready(future); }));
  // As in rclcpp, the FutureAndRequestId wraps a std::future: get() may be called once.
  const auto reply = future.get();
  EXPECT_TRUE(reply->success);
  EXPECT_EQ(reply->message, "later");
  EXPECT_THROW(service->send_response(*pending, response), std::runtime_error);  // already answered
}

TEST_F(ActionTest, GoalFeedbackResultCancel)
{
  auto node = std::make_shared<rclcpp::Node>("action_test_" + suffix());
  const std::string name = "fib_" + suffix();
  std::mutex mutex;
  std::shared_ptr<ServerHandle> accepted;
  auto server = rclcpp_action::create_server<Fibonacci>(
      node.get(), name,  // a raw node pointer, as `this` in a node's constructor
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const Fibonacci::Goal> goal) {
        return goal->order < 0 ? rclcpp_action::GoalResponse::REJECT : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<ServerHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },
      [&](const std::shared_ptr<ServerHandle> handle) {
        std::lock_guard<std::mutex> lock(mutex);
        accepted = handle;
      });
  auto client_node = client_for(node);
  auto client = rclcpp_action::create_client<Fibonacci>(client_node, name);
  ASSERT_TRUE(client->wait_for_action_server(5s));

  Fibonacci::Goal goal;
  goal.order = -1;
  auto rejected = client->async_send_goal(goal);
  ASSERT_TRUE(spin_until(node, [&] { return ready(rejected); }));
  EXPECT_EQ(rejected.get(), nullptr);

  std::atomic<int> feedbacks{0};
  std::atomic<bool> result_called{false};
  rclcpp_action::Client<Fibonacci>::SendGoalOptions options;
  options.feedback_callback = [&](ClientHandle::SharedPtr, const std::shared_ptr<const Fibonacci::Feedback>) { ++feedbacks; };
  options.result_callback = [&](const ClientHandle::WrappedResult &r) {
    result_called = r.code == rclcpp_action::ResultCode::SUCCEEDED;
  };
  goal.order = 5;
  auto future = client->async_send_goal(goal, options);
  ASSERT_TRUE(spin_until(node, [&] { std::lock_guard<std::mutex> lock(mutex); return ready(future) && accepted; }));
  auto handle = future.get();
  ASSERT_NE(handle, nullptr);
  std::shared_ptr<ServerHandle> sh;
  {
    std::lock_guard<std::mutex> lock(mutex);
    sh.swap(accepted);
  }
  EXPECT_EQ(sh->get_goal_id(), handle->get_goal_id());
  EXPECT_EQ(sh->get_goal()->order, 5);
  EXPECT_TRUE(sh->is_executing());
  sh->publish_feedback(std::make_shared<Fibonacci::Feedback>());
  ASSERT_TRUE(spin_until(node, [&] { return feedbacks.load() == 1; }));
  sh->succeed(std::make_shared<Fibonacci::Result>());
  ASSERT_TRUE(spin_until(node, [&] { return result_called.load(); }));
  EXPECT_EQ(handle->get_status(), 4);  // STATUS_SUCCEEDED
  EXPECT_THROW(sh->abort(std::make_shared<Fibonacci::Result>()), std::runtime_error);

  // Cancel, with the result requested while the goal runs.
  auto second = client->async_send_goal(goal);
  ASSERT_TRUE(spin_until(node, [&] { std::lock_guard<std::mutex> lock(mutex); return ready(second) && accepted; }));
  auto handle2 = second.get();
  ASSERT_NE(handle2, nullptr);
  auto result_future = client->async_get_result(handle2);
  auto cancel_future = client->async_cancel_goal(handle2);
  ASSERT_TRUE(spin_until(node, [&] { return ready(cancel_future); }));
  EXPECT_EQ(cancel_future.get()->return_code, 0);
  ASSERT_EQ(cancel_future.get()->goals_canceling.size(), 1u);
  {
    std::lock_guard<std::mutex> lock(mutex);
    sh = accepted;
  }
  EXPECT_TRUE(sh->is_canceling());
  EXPECT_FALSE(ready(result_future));
  sh->canceled(std::make_shared<Fibonacci::Result>());
  ASSERT_TRUE(spin_until(node, [&] { return ready(result_future); }));
  EXPECT_EQ(result_future.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_THROW(client->async_get_result(handle2), rclcpp_action::exceptions::UnknownGoalHandleError);
}
