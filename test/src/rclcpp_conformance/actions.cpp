// rclcpp_action conformance: one source for real rclcpp_action (ROS 2 Jazzy) and LWRCL (Zenoh, Native).
// Goals accepted/rejected/deferred, feedback, succeed/abort/cancel, get_result before and after the goal
// ends, cancel one/all/before a stamp, the status topic, client callbacks, concurrent goals, result expiry.
// example_interfaces/action/Fibonacci comes from action_types.sh (Jazzy does not ship example_interfaces;
// the installed LWRCL headers predate the action umbrella types).
// conformance-setup: action_types.sh
// conformance-include-lwrcl: @WORK@/action_types/lwrcl
// conformance-libs-lwrcl: -lexample_interfaces -laction_msgs -lunique_identifier_msgs -llifecycle_msgs
// conformance-libs-rclcpp: -isystem @WORK@/action_types/ros/install/include/example_interfaces -L@WORK@/action_types/ros/install/lib -Wl,--disable-new-dtags -Wl,-rpath,@WORK@/action_types/ros/install/lib -DCONFORMANCE_ACTION_PREFIX="@WORK@/action_types/ros/install"
// conformance-libs-rclcpp: -lexample_interfaces__rosidl_typesupport_cpp -lexample_interfaces__rosidl_generator_c -lrclcpp_action -lrcl_action -laction_msgs__rosidl_typesupport_cpp -laction_msgs__rosidl_generator_c -lunique_identifier_msgs__rosidl_typesupport_cpp
#include "conformance.hpp"

#include <atomic>
#include <cstdlib>
#include <map>
#include <mutex>
#include <thread>
#include <vector>

#include "action_msgs/msg/goal_status.hpp"
#include "action_msgs/msg/goal_status_array.hpp"
#include "action_msgs/srv/cancel_goal.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "example_interfaces/action/fibonacci.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using Fibonacci = example_interfaces::action::Fibonacci;
using ServerHandle = rclcpp_action::ServerGoalHandle<Fibonacci>;
using ClientHandle = rclcpp_action::ClientGoalHandle<Fibonacci>;
using namespace std::chrono_literals;

namespace
{
// Message constants as rosidl spells them (static members of the message class).
using GoalStatus = action_msgs::msg::GoalStatus;
constexpr int8_t ACCEPTED = GoalStatus::STATUS_ACCEPTED, EXECUTING = GoalStatus::STATUS_EXECUTING,
                 CANCELING = GoalStatus::STATUS_CANCELING, SUCCEEDED = GoalStatus::STATUS_SUCCEEDED,
                 CANCELED = GoalStatus::STATUS_CANCELED, ABORTED = GoalStatus::STATUS_ABORTED;

struct ServerSide
{
  std::mutex mutex;
  std::map<int32_t, std::shared_ptr<ServerHandle>> by_order;  // the last accepted goal of each order
  std::atomic<int> cancel_requests{0};

  std::shared_ptr<ServerHandle> get(int32_t order)
  {
    std::lock_guard<std::mutex> lock(mutex);
    auto it = by_order.find(order);
    return it == by_order.end() ? nullptr : it->second;
  }
  void drop(int32_t order)
  {
    std::lock_guard<std::mutex> lock(mutex);
    by_order.erase(order);
  }
};

std::shared_ptr<Fibonacci::Result> result_of(int32_t order)
{
  auto result = std::make_shared<Fibonacci::Result>();
  int32_t a = 0, b = 1;
  for (int32_t i = 0; i < order; ++i)
  {
    result->sequence.push_back(a);
    int32_t c = a + b;
    a = b;
    b = c;
  }
  return result;
}

template <typename Future>
bool ready(const Future &f)
{
  return f.valid() && f.wait_for(0s) == std::future_status::ready;
}

Fibonacci::Goal goal_of(int32_t order)
{
  Fibonacci::Goal goal;
  goal.order = order;
  return goal;
}
} // namespace

int main(int argc, char **argv)
{
#if defined(CONFORMANCE_REAL_RCLCPP) && defined(CONFORMANCE_ACTION_PREFIX)
  {  // the type support libraries of the locally built example_interfaces are found through ament
    const char *old = std::getenv("AMENT_PREFIX_PATH");
    std::string path = std::string(CONFORMANCE_ACTION_PREFIX) + (old ? std::string(":") + old : std::string());
    setenv("AMENT_PREFIX_PATH", path.c_str(), 1);
  }
#endif
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("action_conformance_" + conformance::unique_suffix());
  const std::string action = "fibonacci_" + conformance::unique_suffix();
  ServerSide server_side;

  auto server = rclcpp_action::create_server<Fibonacci>(
      node, action,
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const Fibonacci::Goal> goal) {
        if (goal->order < 0) return rclcpp_action::GoalResponse::REJECT;
        if (goal->order == 99) return rclcpp_action::GoalResponse::ACCEPT_AND_DEFER;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [&server_side](const std::shared_ptr<ServerHandle> handle) {
        ++server_side.cancel_requests;
        return handle->get_goal()->order == 77 ? rclcpp_action::CancelResponse::REJECT
                                               : rclcpp_action::CancelResponse::ACCEPT;
      },
      [&server_side](const std::shared_ptr<ServerHandle> handle) {
        std::lock_guard<std::mutex> lock(server_side.mutex);
        server_side.by_order[handle->get_goal()->order] = handle;
      });
  auto client = rclcpp_action::create_client<Fibonacci>(node, action);

  // Status topic seen by a plain subscription.
  std::mutex status_mutex;
  action_msgs::msg::GoalStatusArray last_status;
  std::atomic<int> status_messages{0};
  auto status_sub = node->create_subscription<action_msgs::msg::GoalStatusArray>(
      action + "/_action/status", rclcpp::QoS(1).reliable().transient_local(),
      [&](std::shared_ptr<const action_msgs::msg::GoalStatusArray> msg) {
        std::lock_guard<std::mutex> lock(status_mutex);
        last_status = *msg;
        ++status_messages;
      });
  auto status_of = [&](const rclcpp_action::GoalUUID &id) -> int {
    std::lock_guard<std::mutex> lock(status_mutex);
    for (const auto &s : last_status.status_list)
      if (s.goal_info.goal_id.uuid == id) return s.status;
    return -1;
  };

  conformance::section("message constants");
  CHECK(GoalStatus::STATUS_UNKNOWN == 0);
  CHECK(GoalStatus::STATUS_SUCCEEDED == 4);
  CHECK(GoalStatus::STATUS_ABORTED == 6);
  CHECK(action_msgs::srv::CancelGoal::Response::ERROR_REJECTED == 1);
  CHECK(action_msgs::srv::CancelGoal::Response::ERROR_GOAL_TERMINATED == 3);
  CHECK(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE == 3);
  CHECK(lifecycle_msgs::msg::State::TRANSITION_STATE_CONFIGURING == 10);
  CHECK(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE == 1);
  CHECK(lifecycle_msgs::msg::Transition::TRANSITION_ON_ACTIVATE_SUCCESS == 30);
  {
    lifecycle_msgs::msg::State state;
    state.id = lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE;  // usable as a value
    CHECK(state.id == 2);
  }

  conformance::section("discovery");
  bool server_ready = false;
  for (int i = 0; i < 500 && !server_ready; ++i)
  {
    rclcpp::spin_some(node);
    server_ready = client->wait_for_action_server(10ms);
  }
  CHECK(server_ready);
  CHECK(client->action_server_is_ready());

  conformance::section("reject");
  {
    std::atomic<bool> response_called{false};
    std::atomic<bool> got_null{false};
    rclcpp_action::Client<Fibonacci>::SendGoalOptions options;
    options.goal_response_callback = [&](ClientHandle::SharedPtr handle) {
      got_null = handle == nullptr;
      response_called = true;
    };
    auto future = client->async_send_goal(goal_of(-1), options);
    CHECK(conformance::spin_until(node, [&] { return ready(future) && response_called.load(); }, 5000ms));
    CHECK(ready(future) && future.get() == nullptr);
    CHECK(got_null.load());
  }

  conformance::section("accept, feedback, succeed, result callback");
  ClientHandle::SharedPtr finished;
  {
    std::atomic<int> feedback_count{0};
    std::mutex fb_mutex;
    std::vector<int32_t> last_feedback;
    std::atomic<bool> result_called{false};
    ClientHandle::WrappedResult wrapped{};
    std::mutex result_mutex;
    std::atomic<bool> response_ok{false};
    rclcpp_action::Client<Fibonacci>::SendGoalOptions options;
    options.goal_response_callback = [&](ClientHandle::SharedPtr handle) { response_ok = handle != nullptr; };
    options.feedback_callback = [&](ClientHandle::SharedPtr, const std::shared_ptr<const Fibonacci::Feedback> fb) {
      std::lock_guard<std::mutex> lock(fb_mutex);
      last_feedback = fb->sequence;
      ++feedback_count;
    };
    options.result_callback = [&](const ClientHandle::WrappedResult &r) {
      std::lock_guard<std::mutex> lock(result_mutex);
      wrapped = r;
      result_called = true;
    };
    auto future = client->async_send_goal(goal_of(5), options);
    CHECK(conformance::spin_until(node, [&] { return ready(future) && server_side.get(5) != nullptr; }, 5000ms));
    auto handle = ready(future) ? future.get() : nullptr;
    auto sh = server_side.get(5);
    CHECK(handle != nullptr);
    CHECK(response_ok.load());
    CHECK(sh != nullptr);
    if (handle && sh)
    {
      CHECK(handle->get_goal_id() == sh->get_goal_id());
      CHECK(sh->get_goal()->order == 5);
      CHECK(sh->is_executing());
      CHECK(sh->is_active());
      CHECK(!sh->is_canceling());
      // (rclcpp's server leaves the stamp of its goal response zero; LWRCL's sends the acceptance time.)
      CHECK(handle->is_feedback_aware());
      CHECK(handle->is_result_aware());
      // The client may get the EXECUTING status before the goal response and then keep ACCEPTED.
      CHECK(handle->get_status() == ACCEPTED || handle->get_status() == EXECUTING);
      CHECK(conformance::spin_until(node, [&] { return status_of(handle->get_goal_id()) == EXECUTING; }, 3000ms));
      auto fb = std::make_shared<Fibonacci::Feedback>();
      fb->sequence = {0, 1};
      sh->publish_feedback(fb);
      fb->sequence = {0, 1, 1};
      sh->publish_feedback(fb);
      CHECK(conformance::spin_until(node, [&] { return feedback_count.load() >= 2; }, 3000ms));
      {
        std::lock_guard<std::mutex> lock(fb_mutex);
        CHECK(last_feedback == std::vector<int32_t>({0, 1, 1}));
      }
      sh->succeed(result_of(5));
      CHECK(!sh->is_active());
      CHECK(!sh->is_executing());
      CHECK(conformance::spin_until(node, [&] { return result_called.load(); }, 5000ms));
      {
        std::lock_guard<std::mutex> lock(result_mutex);
        CHECK(wrapped.code == rclcpp_action::ResultCode::SUCCEEDED);
        CHECK(wrapped.goal_id == handle->get_goal_id());
        CHECK(wrapped.result && wrapped.result->sequence == result_of(5)->sequence);
      }
      CHECK(handle->get_status() == SUCCEEDED);
      CHECK(conformance::spin_until(node, [&] { return status_of(handle->get_goal_id()) == SUCCEEDED; }, 3000ms));
      CHECK_THROWS(sh->abort(result_of(1)), std::runtime_error);  // already terminal
      finished = handle;
    }
    server_side.drop(5);
  }

  conformance::section("result already received: goal handle no longer known");
  if (finished)
  {
    CHECK_THROWS(client->async_get_result(finished), rclcpp_action::exceptions::UnknownGoalHandleError);
    CHECK_THROWS(client->async_cancel_goal(finished), rclcpp_action::exceptions::UnknownGoalHandleError);
  }

  conformance::section("get_result before the goal ends (abort)");
  {
    auto future = client->async_send_goal(goal_of(3));
    CHECK(conformance::spin_until(node, [&] { return ready(future) && server_side.get(3) != nullptr; }, 5000ms));
    auto handle = ready(future) ? future.get() : nullptr;
    CHECK(handle != nullptr);
    if (handle)
    {
      CHECK(!handle->is_result_aware());
      auto result_future = client->async_get_result(handle);
      CHECK(handle->is_result_aware());
      conformance::spin_until(node, [] { return false; }, 200ms);
      CHECK(!ready(result_future));
      server_side.get(3)->abort(result_of(2));
      CHECK(conformance::spin_until(node, [&] { return ready(result_future); }, 5000ms));
      if (ready(result_future))
      {
        auto r = result_future.get();
        CHECK(r.code == rclcpp_action::ResultCode::ABORTED);
        CHECK(r.result && r.result->sequence == result_of(2)->sequence);
      }
      CHECK(handle->get_status() == ABORTED);
    }
    server_side.drop(3);
  }

  conformance::section("get_result after the goal ended");
  {
    auto future = client->async_send_goal(goal_of(4));
    CHECK(conformance::spin_until(node, [&] { return ready(future) && server_side.get(4) != nullptr; }, 5000ms));
    auto handle = ready(future) ? future.get() : nullptr;
    CHECK(handle != nullptr);
    if (handle)
    {
      server_side.get(4)->succeed(result_of(4));
      CHECK(conformance::spin_until(node, [&] { return handle->get_status() == SUCCEEDED; }, 3000ms));
      std::atomic<bool> callback_called{false};
      auto result_future = client->async_get_result(handle, [&](const ClientHandle::WrappedResult &r) {
        callback_called = r.code == rclcpp_action::ResultCode::SUCCEEDED;
      });
      CHECK(conformance::spin_until(node, [&] { return ready(result_future) && callback_called.load(); }, 5000ms));
      if (ready(result_future)) CHECK(result_future.get().result->sequence == result_of(4)->sequence);
    }
    server_side.drop(4);
  }

  conformance::section("cancel one goal");
  {
    auto future = client->async_send_goal(goal_of(6));
    CHECK(conformance::spin_until(node, [&] { return ready(future) && server_side.get(6) != nullptr; }, 5000ms));
    auto handle = ready(future) ? future.get() : nullptr;
    CHECK(handle != nullptr);
    if (handle)
    {
      auto result_future = client->async_get_result(handle);
      std::atomic<bool> cancel_cb{false};
      auto cancel_future = client->async_cancel_goal(
          handle, [&](std::shared_ptr<rclcpp_action::Client<Fibonacci>::CancelResponse>) { cancel_cb = true; });
      CHECK(conformance::spin_until(node, [&] { return ready(cancel_future) && cancel_cb.load(); }, 5000ms));
      if (ready(cancel_future))
      {
        auto response = cancel_future.get();
        CHECK(response->return_code == 0);
        CHECK(response->goals_canceling.size() == 1u);
        if (!response->goals_canceling.empty())
          CHECK(response->goals_canceling[0].goal_id.uuid == handle->get_goal_id());
      }
      auto sh = server_side.get(6);
      CHECK(sh->is_canceling());
      CHECK(sh->is_active());
      CHECK(conformance::spin_until(node, [&] { return handle->get_status() == CANCELING; }, 3000ms));
      sh->canceled(result_of(1));
      CHECK(conformance::spin_until(node, [&] { return ready(result_future); }, 5000ms));
      if (ready(result_future)) CHECK(result_future.get().code == rclcpp_action::ResultCode::CANCELED);
    }
    server_side.drop(6);
  }

  conformance::section("cancel rejected by the server");
  std::shared_ptr<ServerHandle> rejected_goal;
  ClientHandle::SharedPtr rejected_client_goal;
  {
    auto future = client->async_send_goal(goal_of(77));
    CHECK(conformance::spin_until(node, [&] { return ready(future) && server_side.get(77) != nullptr; }, 5000ms));
    rejected_client_goal = ready(future) ? future.get() : nullptr;
    CHECK(rejected_client_goal != nullptr);
    if (rejected_client_goal)
    {
      auto cancel_future = client->async_cancel_goal(rejected_client_goal);
      CHECK(conformance::spin_until(node, [&] { return ready(cancel_future); }, 5000ms));
      if (ready(cancel_future))
      {
        CHECK(cancel_future.get()->return_code == 1);  // ERROR_REJECTED
        CHECK(cancel_future.get()->goals_canceling.empty());
      }
      rejected_goal = server_side.get(77);
      CHECK(rejected_goal && rejected_goal->is_executing());
    }
  }

  conformance::section("cancel all goals");
  {
    auto f10 = client->async_send_goal(goal_of(10));
    auto f11 = client->async_send_goal(goal_of(11));
    CHECK(conformance::spin_until(node, [&] {
      return ready(f10) && ready(f11) && server_side.get(10) && server_side.get(11);
    }, 5000ms));
    const int before = server_side.cancel_requests.load();
    auto cancel_future = client->async_cancel_all_goals();
    CHECK(conformance::spin_until(node, [&] { return ready(cancel_future); }, 5000ms));
    if (ready(cancel_future))
    {
      auto response = cancel_future.get();
      CHECK(response->return_code == 0);
      CHECK(response->goals_canceling.size() == 2u);  // 10 and 11; 77 is rejected
    }
    CHECK(server_side.cancel_requests.load() - before == 3);
    if (server_side.get(10) && server_side.get(11))
    {
      CHECK(server_side.get(10)->is_canceling());
      CHECK(server_side.get(11)->is_canceling());
      server_side.get(10)->canceled(result_of(0));
      server_side.get(11)->succeed(result_of(11));  // a canceling goal may still succeed
    }
    if (rejected_goal) rejected_goal->abort(result_of(0));
    server_side.drop(10);
    server_side.drop(11);
    server_side.drop(77);
  }

  conformance::section("cancel goals before a stamp");
  {
    auto f1 = client->async_send_goal(goal_of(21));
    CHECK(conformance::spin_until(node, [&] { return ready(f1) && server_side.get(21); }, 5000ms));
    std::this_thread::sleep_for(20ms);
    const rclcpp::Time between = node->now();
    std::this_thread::sleep_for(20ms);
    auto f2 = client->async_send_goal(goal_of(22));
    CHECK(conformance::spin_until(node, [&] { return ready(f2) && server_side.get(22); }, 5000ms));
    auto h1 = ready(f1) ? f1.get() : nullptr;
    auto h2 = ready(f2) ? f2.get() : nullptr;
    CHECK(h1 && h2);
    if (h1 && h2)
    {
      auto cancel_future = client->async_cancel_goals_before(between);
      CHECK(conformance::spin_until(node, [&] { return ready(cancel_future); }, 5000ms));
      if (ready(cancel_future))
      {
        auto response = cancel_future.get();
        CHECK(response->goals_canceling.size() == 1u);
        if (!response->goals_canceling.empty())
          CHECK(response->goals_canceling[0].goal_id.uuid == h1->get_goal_id());
      }
      CHECK(server_side.get(21)->is_canceling());
      CHECK(!server_side.get(22)->is_canceling());
      server_side.get(21)->canceled(result_of(0));
      server_side.get(22)->succeed(result_of(0));
    }
    server_side.drop(21);
    server_side.drop(22);
  }

  conformance::section("deferred execution");
  {
    auto future = client->async_send_goal(goal_of(99));
    CHECK(conformance::spin_until(node, [&] { return ready(future) && server_side.get(99); }, 5000ms));
    auto handle = ready(future) ? future.get() : nullptr;
    auto sh = server_side.get(99);
    CHECK(handle && sh);
    if (handle && sh)
    {
      CHECK(!sh->is_executing());
      CHECK(sh->is_active());
      CHECK(conformance::spin_until(node, [&] { return status_of(handle->get_goal_id()) == ACCEPTED; }, 3000ms));
      CHECK_THROWS(sh->succeed(result_of(1)), std::runtime_error);  // ACCEPTED cannot succeed
      CHECK_THROWS(sh->canceled(result_of(1)), std::runtime_error);  // nor be canceled without a request
      sh->execute();
      CHECK(sh->is_executing());
      CHECK(conformance::spin_until(node, [&] { return handle->get_status() == EXECUTING; }, 3000ms));
      auto result_future = client->async_get_result(handle);
      sh->succeed(result_of(9));
      CHECK(conformance::spin_until(node, [&] { return ready(result_future); }, 5000ms));
    }
    server_side.drop(99);
  }

  conformance::section("concurrent goals");
  {
    const std::vector<int32_t> orders = {31, 32, 33, 34};
    std::map<int32_t, std::shared_future<ClientHandle::SharedPtr>> futures;
    std::mutex results_mutex;
    std::map<int32_t, std::vector<int32_t>> results;
    std::map<int32_t, std::atomic<int>> feedbacks;
    for (auto o : orders) feedbacks[o] = 0;
    for (auto o : orders)
    {
      rclcpp_action::Client<Fibonacci>::SendGoalOptions options;
      options.feedback_callback = [&feedbacks, o](ClientHandle::SharedPtr, const std::shared_ptr<const Fibonacci::Feedback> fb) {
        if (fb->sequence.size() == static_cast<size_t>(o)) ++feedbacks[o];
      };
      options.result_callback = [&, o](const ClientHandle::WrappedResult &r) {
        std::lock_guard<std::mutex> lock(results_mutex);
        results[o] = r.result->sequence;
      };
      futures[o] = client->async_send_goal(goal_of(o), options);
    }
    CHECK(conformance::spin_until(node, [&] {
      for (auto o : orders)
        if (!ready(futures[o]) || !server_side.get(o)) return false;
      return true;
    }, 5000ms));
    std::vector<std::thread> workers;
    for (auto it = orders.rbegin(); it != orders.rend(); ++it)
    {
      auto sh = server_side.get(*it);
      if (!sh) continue;
      workers.emplace_back([sh] {
        const int32_t o = sh->get_goal()->order;
        auto fb = std::make_shared<Fibonacci::Feedback>();
        fb->sequence.assign(static_cast<size_t>(o), 1);
        sh->publish_feedback(fb);
        std::this_thread::sleep_for(std::chrono::milliseconds(5 * (40 - o)));
        sh->succeed(result_of(o));
      });
    }
    CHECK(conformance::spin_until(node, [&] {
      std::lock_guard<std::mutex> lock(results_mutex);
      return results.size() == orders.size();
    }, 8000ms));
    for (auto &w : workers) w.join();
    std::lock_guard<std::mutex> lock(results_mutex);
    bool all_match = results.size() == orders.size();
    for (auto o : orders) all_match = all_match && results[o] == result_of(o)->sequence;
    CHECK(all_match);
    bool feedback_ok = true;
    for (auto o : orders) feedback_ok = feedback_ok && feedbacks[o].load() == 1;
    CHECK(feedback_ok);
    for (auto o : orders) server_side.drop(o);
  }

  conformance::section("goal handle released before the goal ends");
  {
    auto future = client->async_send_goal(goal_of(41));
    CHECK(conformance::spin_until(node, [&] { return ready(future) && server_side.get(41); }, 5000ms));
    auto handle = ready(future) ? future.get() : nullptr;
    if (handle)
    {
      auto result_future = client->async_get_result(handle);
      server_side.drop(41);  // last reference: the goal is canceled
      CHECK(conformance::spin_until(node, [&] { return ready(result_future); }, 5000ms));
      if (ready(result_future)) CHECK(result_future.get().code == rclcpp_action::ResultCode::CANCELED);
    }
  }

  conformance::section("status topic");
  CHECK(status_messages.load() > 0);
  {
    std::lock_guard<std::mutex> lock(status_mutex);
    CHECK(!last_status.status_list.empty());
    bool terminal = true;
    for (const auto &s : last_status.status_list)
      terminal = terminal && (s.status == SUCCEEDED || s.status == CANCELED || s.status == ABORTED);
    CHECK(terminal);
  }

  conformance::section("result expiry (result_timeout)");
  {
    rcl_action_server_options_t options = rcl_action_server_get_default_options();
    options.result_timeout.nanoseconds = RCL_MS_TO_NS(300);
    const std::string short_action = action + "_short";
    std::shared_ptr<ServerHandle> held;
    std::mutex held_mutex;
    auto short_server = rclcpp_action::create_server<Fibonacci>(
        node, short_action,
        [](const rclcpp_action::GoalUUID &, std::shared_ptr<const Fibonacci::Goal>) {
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const std::shared_ptr<ServerHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },
        [&](const std::shared_ptr<ServerHandle> handle) {
          std::lock_guard<std::mutex> lock(held_mutex);
          held = handle;
        },
        options);
    auto short_client = rclcpp_action::create_client<Fibonacci>(node, short_action);
    bool ok = false;
    for (int i = 0; i < 500 && !ok; ++i)
    {
      rclcpp::spin_some(node);
      ok = short_client->wait_for_action_server(10ms);
    }
    CHECK(ok);
    auto future = short_client->async_send_goal(goal_of(2));
    CHECK(conformance::spin_until(node, [&] {
      std::lock_guard<std::mutex> lock(held_mutex);
      return ready(future) && held != nullptr;
    }, 5000ms));
    auto handle = ready(future) ? future.get() : nullptr;
    if (handle)
    {
      {
        std::lock_guard<std::mutex> lock(held_mutex);
        held->succeed(result_of(2));
      }
      conformance::spin_until(node, [] { return false; }, 1500ms);
      auto result_future = short_client->async_get_result(handle);
      CHECK(conformance::spin_until(node, [&] { return ready(result_future); }, 5000ms));
      if (ready(result_future)) CHECK(result_future.get().code == rclcpp_action::ResultCode::UNKNOWN);
    }
  }

  server.reset();
  client.reset();
  rclcpp::shutdown();
  return conformance::finish();
}
