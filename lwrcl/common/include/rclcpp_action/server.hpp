// rclcpp_action/server.hpp for LWRCL: rclcpp_action::Server and ServerGoalHandle (ROS 2 Jazzy API).
//
// An action is rcl_action's set of entities, so LWRCL actions talk to ROS 2 actions (rmw_zenoh_cpp):
//   <action>/_action/send_goal    service  ActionT::Impl::SendGoalService
//   <action>/_action/cancel_goal  service  action_msgs/srv/CancelGoal
//   <action>/_action/get_result   service  ActionT::Impl::GetResultService (answered when the goal ends)
//   <action>/_action/feedback     topic    ActionT::Impl::FeedbackMessage
//   <action>/_action/status       topic    action_msgs/msg/GoalStatusArray (reliable, transient local, depth 1)
// Goal states, cancel rules and result expiry (result_timeout) follow rcl_action. Header-only: built
// on rclcpp::Node services (deferred responses), publishers and a timer.
#ifndef RCLCPP_ACTION__SERVER_HPP_
#define RCLCPP_ACTION__SERVER_HPP_

#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp_action/types.hpp"

namespace rclcpp_action
{
enum class GoalResponse : int8_t
{
  REJECT = 1,
  ACCEPT_AND_EXECUTE = 2,
  ACCEPT_AND_DEFER = 3,
};

enum class CancelResponse : int8_t
{
  REJECT = 1,
  ACCEPT = 2,
};

class ServerBase
{
public:
  using SharedPtr = std::shared_ptr<ServerBase>;
  virtual ~ServerBase() = default;
};

class ServerGoalHandleBase
{
public:
  virtual ~ServerGoalHandleBase() = default;
  virtual bool is_canceling() const = 0;
  virtual bool is_active() const = 0;
  virtual bool is_executing() const = 0;
};

template <typename ActionT>
class Server;
template <typename ActionT>
class ServerGoalHandle;

namespace detail
{
template <typename ActionT>
class ServerCore : public std::enable_shared_from_this<ServerCore<ActionT>>
{
public:
  using Goal = typename ActionT::Goal;
  using Result = typename ActionT::Result;
  using SendGoalService = typename ActionT::Impl::SendGoalService;
  using GetResultService = typename ActionT::Impl::GetResultService;
  using CancelGoalService = typename ActionT::Impl::CancelGoalService;
  using FeedbackMessage = typename ActionT::Impl::FeedbackMessage;
  using GoalStatusMessage = typename ActionT::Impl::GoalStatusMessage;
  using ResultResponse = typename GetResultService::Response;
  using GoalCallback = std::function<GoalResponse(const GoalUUID &, std::shared_ptr<const Goal>)>;
  using CancelCallback = std::function<CancelResponse(std::shared_ptr<ServerGoalHandle<ActionT>>)>;
  using AcceptedCallback = std::function<void(std::shared_ptr<ServerGoalHandle<ActionT>>)>;

  struct GoalRec
  {
    GoalInfo info;
    int8_t status = STATUS_ACCEPTED;
    std::weak_ptr<ServerGoalHandle<ActionT>> handle;
    std::shared_ptr<ResultResponse> result;     // set when terminal
    std::vector<rmw_request_id_t> waiting;     // get_result requests to answer when terminal
    std::chrono::steady_clock::time_point terminal_at;
  };

  std::mutex mutex;          // goals and their states
  std::mutex publish_mutex;  // status snapshots go out in order
  std::vector<std::shared_ptr<GoalRec>> goals;  // in acceptance order, as rcl_action lists them
  GoalCallback handle_goal;
  CancelCallback handle_cancel;
  AcceptedCallback handle_accepted;
  std::chrono::nanoseconds result_timeout{0};
  rclcpp::Clock::SharedPtr clock;
  rclcpp::Logger logger;
  typename rclcpp::Service<SendGoalService>::SharedPtr send_goal_service;
  typename rclcpp::Service<CancelGoalService>::SharedPtr cancel_service;
  typename rclcpp::Service<GetResultService>::SharedPtr result_service;
  typename rclcpp::Publisher<FeedbackMessage>::SharedPtr feedback_publisher;
  typename rclcpp::Publisher<GoalStatusMessage>::SharedPtr status_publisher;
  rclcpp::TimerBase::SharedPtr expire_timer;

  explicit ServerCore(rclcpp::Logger log) : logger(std::move(log)) {}

  std::shared_ptr<GoalRec> find_locked(const GoalUUID &uuid) const
  {
    for (const auto &g : goals)
      if (g->info.goal_id.uuid == uuid) return g;
    return nullptr;
  }

  void publish_status()
  {
    std::lock_guard<std::mutex> order(publish_mutex);
    GoalStatusMessage msg;
    {
      std::lock_guard<std::mutex> lock(mutex);
      msg.status_list.reserve(goals.size());
      for (const auto &g : goals)
      {
        GoalStatus s;
        s.goal_info = g->info;
        s.status = g->status;
        msg.status_list.push_back(std::move(s));
      }
    }
    if (status_publisher) status_publisher->publish(msg);
  }

  void publish_feedback(const GoalUUID &uuid, const typename ActionT::Feedback &feedback)
  {
    FeedbackMessage msg;
    msg.goal_id.uuid = uuid;
    msg.feedback = feedback;
    if (feedback_publisher) feedback_publisher->publish(msg);
  }

  // rcl_action's goal state machine. Throws on an invalid transition, as rclcpp does.
  static int8_t next_state(int8_t status, int8_t event_target)
  {
    switch (event_target)
    {
    case STATUS_EXECUTING:
      if (status == STATUS_ACCEPTED) return STATUS_EXECUTING;
      break;
    case STATUS_CANCELING:
      if (status == STATUS_ACCEPTED || status == STATUS_EXECUTING) return STATUS_CANCELING;
      break;
    case STATUS_SUCCEEDED:
    case STATUS_ABORTED:
      if (status == STATUS_EXECUTING || status == STATUS_CANCELING) return event_target;
      break;
    case STATUS_CANCELED:
      if (status == STATUS_CANCELING) return STATUS_CANCELED;
      break;
    default:
      break;
    }
    return STATUS_UNKNOWN;
  }

  static const char *state_name(int8_t s)
  {
    switch (s)
    {
    case STATUS_ACCEPTED: return "ACCEPTED";
    case STATUS_EXECUTING: return "EXECUTING";
    case STATUS_CANCELING: return "CANCELING";
    case STATUS_SUCCEEDED: return "SUCCEEDED";
    case STATUS_CANCELED: return "CANCELED";
    case STATUS_ABORTED: return "ABORTED";
    default: return "UNKNOWN";
    }
  }

  void transition(const std::shared_ptr<GoalRec> &rec, int8_t target)
  {
    {
      std::lock_guard<std::mutex> lock(mutex);
      int8_t next = next_state(rec->status, target);
      if (next == STATUS_UNKNOWN)
      {
        throw std::runtime_error(std::string("goal_handle attempted invalid transition from state ") +
                                 state_name(rec->status) + " to " + state_name(target));
      }
      rec->status = next;
    }
    publish_status();
  }

  void terminate(const std::shared_ptr<GoalRec> &rec, int8_t target, const std::shared_ptr<Result> &result)
  {
    std::shared_ptr<ResultResponse> response;
    std::vector<rmw_request_id_t> waiting;
    {
      std::lock_guard<std::mutex> lock(mutex);
      int8_t next = next_state(rec->status, target);
      if (next == STATUS_UNKNOWN)
      {
        throw std::runtime_error(std::string("goal_handle attempted invalid transition from state ") +
                                 state_name(rec->status) + " to " + state_name(target));
      }
      rec->status = next;
      response = std::make_shared<ResultResponse>();
      response->status = next;
      if (result) response->result = *result;
      rec->result = response;
      rec->terminal_at = std::chrono::steady_clock::now();
      waiting.swap(rec->waiting);
    }
    // As rclcpp: the result first, then the status.
    for (auto &header : waiting) send_result(header, *response);
    publish_status();
  }

  void send_result(rmw_request_id_t &header, ResultResponse &response)
  {
    try
    {
      if (result_service) result_service->send_response(header, response);
    }
    catch (const std::exception &e)
    {
      RCLCPP_WARN(logger, "Failed to send a goal result: %s", e.what());
    }
  }

  void on_send_goal(const std::shared_ptr<rmw_request_id_t> &header,
                    const std::shared_ptr<typename SendGoalService::Request> &request)
  {
    const GoalUUID uuid = request->goal_id.uuid;
    bool duplicate;
    {
      std::lock_guard<std::mutex> lock(mutex);
      duplicate = find_locked(uuid) != nullptr;
    }
    // The goal shares the request (as rclcpp's handle does).
    std::shared_ptr<const Goal> goal(request, &request->goal);
    GoalResponse user = GoalResponse::REJECT;
    if (duplicate)
    {
      RCLCPP_WARN(logger, "Rejecting a goal with a goal id already in use");
    }
    else if (handle_goal)
    {
      user = handle_goal(uuid, goal);
    }
    typename SendGoalService::Response response;
    response.accepted = user == GoalResponse::ACCEPT_AND_EXECUTE || user == GoalResponse::ACCEPT_AND_DEFER;
    std::shared_ptr<GoalRec> rec;
    if (response.accepted)
    {
      rec = std::make_shared<GoalRec>();
      rec->info.goal_id.uuid = uuid;
      set_stamp(rec->info.stamp, clock ? clock->now().nanoseconds() : 0);
      response.stamp = rec->info.stamp;
      std::lock_guard<std::mutex> lock(mutex);
      goals.push_back(rec);
    }
    send_goal_service->send_response(*header, response);
    if (!rec) return;

    std::shared_ptr<ServerGoalHandle<ActionT>> handle(
        new ServerGoalHandle<ActionT>(this->shared_from_this(), rec, goal));
    {
      std::lock_guard<std::mutex> lock(mutex);
      rec->handle = handle;
      if (user == GoalResponse::ACCEPT_AND_EXECUTE) rec->status = STATUS_EXECUTING;
    }
    publish_status();
    if (handle_accepted) handle_accepted(handle);
  }

  void on_get_result(const std::shared_ptr<rmw_request_id_t> &header,
                     const std::shared_ptr<typename GetResultService::Request> &request)
  {
    ResultResponse response;
    {
      std::lock_guard<std::mutex> lock(mutex);
      auto rec = find_locked(request->goal_id.uuid);
      if (rec && !rec->result)
      {
        rec->waiting.push_back(*header);
        return;
      }
      if (rec) response = *rec->result;
      else response.status = STATUS_UNKNOWN;
    }
    send_result(*header, response);
  }

  void on_cancel(const std::shared_ptr<typename CancelGoalService::Request> &request,
                 const std::shared_ptr<typename CancelGoalService::Response> &response)
  {
    const GoalUUID id = request->goal_info.goal_id.uuid;
    const int64_t stamp = stamp_ns(request->goal_info.stamp);
    const bool zero_id = is_zero(id);
    std::vector<std::shared_ptr<GoalRec>> candidates;
    bool found = false;
    {
      std::lock_guard<std::mutex> lock(mutex);
      for (const auto &g : goals)
      {
        const bool same = !zero_id && g->info.goal_id.uuid == id;
        found = found || same;
        const bool match = (zero_id && stamp == 0) || same || (stamp != 0 && stamp_ns(g->info.stamp) <= stamp);
        if (match && (g->status == STATUS_ACCEPTED || g->status == STATUS_EXECUTING)) candidates.push_back(g);
      }
    }
    response->return_code = CANCEL_ERROR_NONE;
    if (candidates.empty() && !zero_id)
    {
      response->return_code = found ? CANCEL_ERROR_GOAL_TERMINATED : CANCEL_ERROR_UNKNOWN_GOAL_ID;
    }
    bool changed = false;
    for (const auto &rec : candidates)
    {
      auto handle = rec->handle.lock();
      if (!handle) continue;
      CancelResponse user = handle_cancel ? handle_cancel(handle) : CancelResponse::REJECT;
      if (user != CancelResponse::ACCEPT) continue;
      std::lock_guard<std::mutex> lock(mutex);
      if (rec->status == STATUS_ACCEPTED || rec->status == STATUS_EXECUTING)
      {
        rec->status = STATUS_CANCELING;
        response->goals_canceling.push_back(rec->info);
        changed = true;
      }
    }
    if (response->goals_canceling.empty() && response->return_code == CANCEL_ERROR_NONE)
    {
      response->return_code = CANCEL_ERROR_REJECTED;
    }
    if (changed) publish_status();
  }

  void expire()
  {
    const auto now = std::chrono::steady_clock::now();
    bool removed = false;
    {
      std::lock_guard<std::mutex> lock(mutex);
      auto it = std::remove_if(goals.begin(), goals.end(), [&](const std::shared_ptr<GoalRec> &g) {
        return g->result && g->waiting.empty() && now - g->terminal_at >= result_timeout;
      });
      removed = it != goals.end();
      goals.erase(it, goals.end());
    }
    if (removed) publish_status();
  }
};
} // namespace detail

template <typename ActionT>
class ServerGoalHandle : public ServerGoalHandleBase
{
public:
  using SharedPtr = std::shared_ptr<ServerGoalHandle<ActionT>>;
  using ConstSharedPtr = std::shared_ptr<const ServerGoalHandle<ActionT>>;

  void publish_feedback(std::shared_ptr<typename ActionT::Feedback> feedback_msg)
  {
    if (!feedback_msg) throw std::invalid_argument("publish_feedback: feedback is null");
    if (auto core = core_.lock()) core->publish_feedback(get_goal_id(), *feedback_msg);
  }

  void abort(std::shared_ptr<typename ActionT::Result> result_msg) { terminate(detail::STATUS_ABORTED, result_msg); }
  void succeed(std::shared_ptr<typename ActionT::Result> result_msg) { terminate(detail::STATUS_SUCCEEDED, result_msg); }
  void canceled(std::shared_ptr<typename ActionT::Result> result_msg) { terminate(detail::STATUS_CANCELED, result_msg); }

  void execute()
  {
    if (auto core = core_.lock()) core->transition(rec_, detail::STATUS_EXECUTING);
    else set_local(detail::STATUS_EXECUTING);
  }

  const std::shared_ptr<const typename ActionT::Goal> get_goal() const { return goal_; }
  const GoalUUID &get_goal_id() const { return uuid_; }

  bool is_canceling() const override { return status() == detail::STATUS_CANCELING; }
  bool is_active() const override { return detail::is_active(status()); }
  bool is_executing() const override { return status() == detail::STATUS_EXECUTING; }

  virtual ~ServerGoalHandle()
  {
    // As rclcpp: a goal whose handle goes away before it ends is canceled (with an empty result).
    auto core = core_.lock();
    if (!core) return;
    try
    {
      int8_t s = status();
      if (s == detail::STATUS_ACCEPTED || s == detail::STATUS_EXECUTING)
      {
        std::lock_guard<std::mutex> lock(core->mutex);
        rec_->status = detail::STATUS_CANCELING;
        s = detail::STATUS_CANCELING;
      }
      if (s == detail::STATUS_CANCELING) core->terminate(rec_, detail::STATUS_CANCELED, nullptr);
    }
    catch (...)
    {
    }
  }

protected:
  using Core = detail::ServerCore<ActionT>;
  ServerGoalHandle(std::shared_ptr<Core> core, std::shared_ptr<typename Core::GoalRec> rec,
                   std::shared_ptr<const typename ActionT::Goal> goal)
      : core_(core), rec_(std::move(rec)), goal_(std::move(goal)), uuid_(rec_->info.goal_id.uuid)
  {
  }

private:
  friend Core;

  int8_t status() const
  {
    if (auto core = core_.lock())
    {
      std::lock_guard<std::mutex> lock(core->mutex);
      return rec_->status;
    }
    return rec_->status;
  }

  void set_local(int8_t target)
  {
    int8_t next = Core::next_state(rec_->status, target);
    if (next == detail::STATUS_UNKNOWN) throw std::runtime_error("goal_handle attempted invalid transition");
    rec_->status = next;
  }

  void terminate(int8_t target, const std::shared_ptr<typename ActionT::Result> &result)
  {
    if (auto core = core_.lock()) core->terminate(rec_, target, result);
    else set_local(target);
  }

  std::weak_ptr<Core> core_;
  std::shared_ptr<typename Core::GoalRec> rec_;
  const std::shared_ptr<const typename ActionT::Goal> goal_;
  const GoalUUID uuid_;
};

template <typename ActionT>
class Server : public ServerBase, public std::enable_shared_from_this<Server<ActionT>>
{
public:
  using SharedPtr = std::shared_ptr<Server<ActionT>>;
  using GoalCallback = std::function<GoalResponse(const GoalUUID &, std::shared_ptr<const typename ActionT::Goal>)>;
  using CancelCallback = std::function<CancelResponse(std::shared_ptr<ServerGoalHandle<ActionT>>)>;
  using AcceptedCallback = std::function<void(std::shared_ptr<ServerGoalHandle<ActionT>>)>;

  // Use rclcpp_action::create_server().
  Server(rclcpp::Node *node, const std::string &name, const rcl_action_server_options_t &options,
         GoalCallback handle_goal, CancelCallback handle_cancel, AcceptedCallback handle_accepted,
         rclcpp::CallbackGroup::SharedPtr group = nullptr)
  {
    using Core = detail::ServerCore<ActionT>;
    if (!node) throw std::invalid_argument("rclcpp_action::Server: node is null");
    if (name.empty()) throw std::invalid_argument("rclcpp_action::Server: empty action name");
    core_ = std::make_shared<Core>(node->get_logger());
    core_->handle_goal = std::move(handle_goal);
    core_->handle_cancel = std::move(handle_cancel);
    core_->handle_accepted = std::move(handle_accepted);
    core_->result_timeout = std::chrono::nanoseconds(std::max<int64_t>(0, options.result_timeout.nanoseconds));
    core_->clock = node->get_clock();
    std::weak_ptr<Core> weak = core_;
    const std::string base = name + "/_action/";
    core_->status_publisher = node->template create_publisher<typename Core::GoalStatusMessage>(
        base + "status", rclcpp::QoS(1).reliable().transient_local());
    core_->feedback_publisher =
        node->template create_publisher<typename Core::FeedbackMessage>(base + "feedback", rclcpp::QoS(10));
    core_->result_service = node->template create_service<typename Core::GetResultService>(
        base + "get_result",
        [weak](std::shared_ptr<rmw_request_id_t> header,
               std::shared_ptr<typename Core::GetResultService::Request> request) {
          if (auto core = weak.lock()) core->on_get_result(header, request);
        },
        rclcpp::ServicesQoS(), group);
    core_->cancel_service = node->template create_service<typename Core::CancelGoalService>(
        base + "cancel_goal",
        [weak](std::shared_ptr<typename Core::CancelGoalService::Request> request,
               std::shared_ptr<typename Core::CancelGoalService::Response> response) {
          if (auto core = weak.lock()) core->on_cancel(request, response);
        },
        rclcpp::ServicesQoS(), group);
    core_->send_goal_service = node->template create_service<typename Core::SendGoalService>(
        base + "send_goal",
        [weak](std::shared_ptr<rmw_request_id_t> header,
               std::shared_ptr<typename Core::SendGoalService::Request> request) {
          if (auto core = weak.lock()) core->on_send_goal(header, request);
        },
        rclcpp::ServicesQoS(), group);
    // Results expire result_timeout after their goal ended.
    auto period = std::min<std::chrono::nanoseconds>(std::chrono::seconds(1),
        std::max<std::chrono::nanoseconds>(std::chrono::milliseconds(10), core_->result_timeout));
    core_->expire_timer = node->create_wall_timer(period, [weak]() {
      if (auto core = weak.lock()) core->expire();
    }, group);
    core_->publish_status();
  }

  virtual ~Server()
  {
    if (!core_) return;
    if (core_->expire_timer) core_->expire_timer->cancel();
    detail::stop_entity(core_->send_goal_service);
    detail::stop_entity(core_->cancel_service);
    detail::stop_entity(core_->result_service);
  }

  Server(const Server &) = delete;
  Server &operator=(const Server &) = delete;

private:
  std::shared_ptr<detail::ServerCore<ActionT>> core_;
};
} // namespace rclcpp_action

#endif // RCLCPP_ACTION__SERVER_HPP_
