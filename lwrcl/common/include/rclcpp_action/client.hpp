// rclcpp_action/client.hpp for LWRCL: rclcpp_action::Client and ClientGoalHandle (ROS 2 Jazzy API),
// over rcl_action's services and topics (see server.hpp).
//
// Threads: on the Zenoh backend the goal response, result and cancel callbacks run on the thread that
// receives the service reply (as LWRCL's service clients do), feedback and status callbacks in the
// executor spinning the node. On Native IPC they all run in the executor. Spin the node, as with rclcpp.
#ifndef RCLCPP_ACTION__CLIENT_HPP_
#define RCLCPP_ACTION__CLIENT_HPP_

#include <chrono>
#include <exception>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp_action/exceptions.hpp"
#include "rclcpp_action/types.hpp"

namespace rclcpp_action
{
enum class ResultCode : int8_t
{
  UNKNOWN = 0,
  SUCCEEDED = 4,
  CANCELED = 5,
  ABORTED = 6,
};

template <typename ActionT>
class Client;

template <typename ActionT>
class ClientGoalHandle
{
public:
  using SharedPtr = std::shared_ptr<ClientGoalHandle<ActionT>>;
  using ConstSharedPtr = std::shared_ptr<const ClientGoalHandle<ActionT>>;
  using WeakPtr = std::weak_ptr<ClientGoalHandle<ActionT>>;

  struct WrappedResult
  {
    GoalUUID goal_id;
    ResultCode code;
    std::shared_ptr<typename ActionT::Result> result;
  };

  using Feedback = typename ActionT::Feedback;
  using Result = typename ActionT::Result;
  using FeedbackCallback = std::function<void(typename ClientGoalHandle<ActionT>::SharedPtr,
                                              const std::shared_ptr<const Feedback>)>;
  using ResultCallback = std::function<void(const WrappedResult &result)>;

  virtual ~ClientGoalHandle() = default;

  const GoalUUID &get_goal_id() const { return info_.goal_id.uuid; }
  rclcpp::Time get_goal_stamp() const { return rclcpp::Time(info_.stamp); }

  int8_t get_status()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_;
  }

  bool is_feedback_aware()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return static_cast<bool>(feedback_callback_);
  }

  bool is_result_aware()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return is_result_aware_;
  }

private:
  friend class Client<ActionT>;

  ClientGoalHandle(const GoalInfo &info, FeedbackCallback feedback_callback, ResultCallback result_callback)
      : info_(info), result_future_(result_promise_.get_future()),
        feedback_callback_(std::move(feedback_callback)), result_callback_(std::move(result_callback))
  {
  }

  std::shared_future<WrappedResult> async_get_result()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!is_result_aware_) throw exceptions::UnawareGoalHandleError();
    return result_future_;
  }

  void set_feedback_callback(FeedbackCallback callback)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    feedback_callback_ = std::move(callback);
  }

  void set_result_callback(ResultCallback callback)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    result_callback_ = std::move(callback);
  }

  // Returns the previous awareness.
  bool set_result_awareness(bool awareness)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    bool previous = is_result_aware_;
    is_result_aware_ = awareness;
    return previous;
  }

  void set_status(int8_t status)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (result_set_) return;  // the result's status is final
    status_ = status;
  }

  void set_result(const WrappedResult &wrapped_result)
  {
    ResultCallback callback;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (result_set_ || invalidate_exception_) return;
      result_set_ = true;
      status_ = static_cast<int8_t>(wrapped_result.code);
      result_promise_.set_value(wrapped_result);
      callback = result_callback_;
    }
    if (callback) callback(wrapped_result);
  }

  void invalidate(const exceptions::UnawareGoalHandleError &ex)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (invalidate_exception_ || result_set_) return;
    is_result_aware_ = false;
    invalidate_exception_ = std::make_exception_ptr(ex);
    status_ = detail::STATUS_UNKNOWN;
    result_promise_.set_exception(invalidate_exception_);
  }

  std::exception_ptr invalidated() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return invalidate_exception_;
  }

  void call_feedback_callback(SharedPtr self, std::shared_ptr<const Feedback> feedback)
  {
    FeedbackCallback callback;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      callback = feedback_callback_;
    }
    if (callback) callback(std::move(self), std::move(feedback));
  }

  GoalInfo info_;
  std::promise<WrappedResult> result_promise_;
  std::shared_future<WrappedResult> result_future_;
  FeedbackCallback feedback_callback_;
  ResultCallback result_callback_;
  int8_t status_ = detail::STATUS_ACCEPTED;
  bool is_result_aware_ = false;
  bool result_set_ = false;
  std::exception_ptr invalidate_exception_;
  mutable std::mutex mutex_;
};

class ClientBase
{
public:
  using SharedPtr = std::shared_ptr<ClientBase>;
  virtual ~ClientBase() = default;

  virtual bool action_server_is_ready() const = 0;

  template <typename RepT = int64_t, typename RatioT = std::milli>
  bool wait_for_action_server(std::chrono::duration<RepT, RatioT> timeout = std::chrono::duration<RepT, RatioT>(-1))
  {
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(timeout);
    const auto end = std::chrono::steady_clock::now() + ns;
    while (rclcpp::ok())
    {
      if (action_server_is_ready()) return true;
      if (ns.count() >= 0 && std::chrono::steady_clock::now() >= end) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return action_server_is_ready();
  }
};

template <typename ActionT>
class Client : public ClientBase, public std::enable_shared_from_this<Client<ActionT>>
{
public:
  using SharedPtr = std::shared_ptr<Client<ActionT>>;
  using Goal = typename ActionT::Goal;
  using Feedback = typename ActionT::Feedback;
  using GoalHandle = ClientGoalHandle<ActionT>;
  using WrappedResult = typename GoalHandle::WrappedResult;
  using GoalResponseCallback = std::function<void(typename GoalHandle::SharedPtr)>;
  using FeedbackCallback = typename GoalHandle::FeedbackCallback;
  using ResultCallback = typename GoalHandle::ResultCallback;
  using CancelRequest = typename ActionT::Impl::CancelGoalService::Request;
  using CancelResponse = typename ActionT::Impl::CancelGoalService::Response;
  using CancelCallback = std::function<void(std::shared_ptr<CancelResponse>)>;

  struct SendGoalOptions
  {
    SendGoalOptions() : goal_response_callback(nullptr), feedback_callback(nullptr), result_callback(nullptr) {}
    GoalResponseCallback goal_response_callback;
    FeedbackCallback feedback_callback;
    ResultCallback result_callback;
  };

private:
  using SendGoalService = typename ActionT::Impl::SendGoalService;
  using GetResultService = typename ActionT::Impl::GetResultService;
  using CancelGoalService = typename ActionT::Impl::CancelGoalService;
  using FeedbackMessage = typename ActionT::Impl::FeedbackMessage;
  using GoalStatusMessage = typename ActionT::Impl::GoalStatusMessage;

  struct Core
  {
    std::recursive_mutex mutex;
    std::map<GoalUUID, std::weak_ptr<GoalHandle>> goal_handles;
    typename rclcpp::Client<SendGoalService>::SharedPtr send_goal_client;
    typename rclcpp::Client<GetResultService>::SharedPtr result_client;
    typename rclcpp::Client<CancelGoalService>::SharedPtr cancel_client;
    std::shared_ptr<void> feedback_subscription;
    std::shared_ptr<void> status_subscription;
    std::mt19937_64 random{std::random_device{}() ^
                           static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count())};

    typename GoalHandle::SharedPtr lookup(const GoalUUID &id)
    {
      std::lock_guard<std::recursive_mutex> lock(mutex);
      auto it = goal_handles.find(id);
      if (it == goal_handles.end()) return nullptr;
      auto handle = it->second.lock();
      if (!handle) goal_handles.erase(it);  // no user reference left
      return handle;
    }
  };

public:
  // Use rclcpp_action::create_client().
  Client(rclcpp::Node *node, const std::string &action_name, rclcpp::CallbackGroup::SharedPtr group = nullptr)
      : core_(std::make_shared<Core>())
  {
    if (!node) throw std::invalid_argument("rclcpp_action::Client: node is null");
    if (action_name.empty()) throw std::invalid_argument("rclcpp_action::Client: empty action name");
    const std::string base = action_name + "/_action/";
    core_->send_goal_client = node->template create_client<SendGoalService>(base + "send_goal", rclcpp::ServicesQoS(), group);
    core_->cancel_client = node->template create_client<CancelGoalService>(base + "cancel_goal", rclcpp::ServicesQoS(), group);
    core_->result_client = node->template create_client<GetResultService>(base + "get_result", rclcpp::ServicesQoS(), group);
    std::weak_ptr<Core> weak = core_;
    core_->feedback_subscription = node->template create_subscription<FeedbackMessage>(
        base + "feedback", rclcpp::QoS(10), [weak](std::shared_ptr<const FeedbackMessage> message) {
          auto core = weak.lock();
          if (!core || !message) return;
          auto handle = core->lookup(message->goal_id.uuid);
          if (!handle) return;
          auto feedback = std::make_shared<Feedback>(message->feedback);
          handle->call_feedback_callback(handle, feedback);
        });
    core_->status_subscription = node->template create_subscription<GoalStatusMessage>(
        base + "status", rclcpp::QoS(1).reliable().transient_local(),
        [weak](std::shared_ptr<const GoalStatusMessage> message) {
          auto core = weak.lock();
          if (!core || !message) return;
          for (const auto &status : message->status_list)
          {
            if (auto handle = core->lookup(status.goal_info.goal_id.uuid)) handle->set_status(status.status);
          }
        });
  }

  virtual ~Client()
  {
    std::lock_guard<std::recursive_mutex> lock(core_->mutex);
    for (auto &entry : core_->goal_handles)
    {
      if (auto handle = entry.second.lock()) handle->invalidate(exceptions::UnawareGoalHandleError());
    }
    core_->goal_handles.clear();
  }

  Client(const Client &) = delete;
  Client &operator=(const Client &) = delete;

  bool action_server_is_ready() const override
  {
    return core_->send_goal_client->service_is_ready() && core_->cancel_client->service_is_ready() &&
           core_->result_client->service_is_ready();
  }

  std::shared_future<typename GoalHandle::SharedPtr> async_send_goal(const Goal &goal,
                                                                     const SendGoalOptions &options = SendGoalOptions())
  {
    auto promise = std::make_shared<std::promise<typename GoalHandle::SharedPtr>>();
    std::shared_future<typename GoalHandle::SharedPtr> future(promise->get_future());
    auto request = std::make_shared<typename SendGoalService::Request>();
    {
      std::lock_guard<std::recursive_mutex> lock(core_->mutex);
      for (auto &b : request->goal_id.uuid) b = static_cast<uint8_t>(core_->random());
      // Forget goals without user references (as rclcpp does here).
      for (auto it = core_->goal_handles.begin(); it != core_->goal_handles.end();)
      {
        if (it->second.expired()) it = core_->goal_handles.erase(it);
        else ++it;
      }
    }
    request->goal = goal;
    std::weak_ptr<Core> weak = core_;
    auto on_response = [weak, request, options, promise](
                           typename rclcpp::Client<SendGoalService>::SharedFuture response_future) {
      std::shared_ptr<typename SendGoalService::Response> response;
      try
      {
        response = response_future.get();
      }
      catch (...)
      {
        promise->set_exception(std::current_exception());
        return;
      }
      auto core = weak.lock();
      if (!response->accepted || !core)
      {
        promise->set_value(nullptr);
        if (options.goal_response_callback) options.goal_response_callback(nullptr);
        return;
      }
      GoalInfo info;
      info.goal_id.uuid = request->goal_id.uuid;
      info.stamp = response->stamp;
      std::shared_ptr<GoalHandle> handle(new GoalHandle(info, options.feedback_callback, options.result_callback));
      {
        std::lock_guard<std::recursive_mutex> lock(core->mutex);
        core->goal_handles[handle->get_goal_id()] = handle;
      }
      promise->set_value(handle);
      if (options.goal_response_callback) options.goal_response_callback(handle);
      if (options.result_callback) make_result_aware(core, handle);
    };
    try
    {
      core_->send_goal_client->async_send_request(request, std::move(on_response));
    }
    catch (...)
    {
      try { promise->set_exception(std::current_exception()); } catch (...) {}
    }
    return future;
  }

  std::shared_future<WrappedResult> async_get_result(typename GoalHandle::SharedPtr goal_handle,
                                                     ResultCallback result_callback = nullptr)
  {
    if (!goal_handle || !known(goal_handle)) throw exceptions::UnknownGoalHandleError();
    if (auto ex = goal_handle->invalidated()) std::rethrow_exception(ex);
    if (result_callback) goal_handle->set_result_callback(result_callback);
    make_result_aware(core_, goal_handle);
    return goal_handle->async_get_result();
  }

  std::shared_future<std::shared_ptr<CancelResponse>> async_cancel_goal(typename GoalHandle::SharedPtr goal_handle,
                                                                        CancelCallback cancel_callback = nullptr)
  {
    if (!goal_handle || !known(goal_handle)) throw exceptions::UnknownGoalHandleError();
    auto request = std::make_shared<CancelRequest>();
    request->goal_info.goal_id.uuid = goal_handle->get_goal_id();
    return async_cancel(request, std::move(cancel_callback));
  }

  std::shared_future<std::shared_ptr<CancelResponse>> async_cancel_all_goals(CancelCallback cancel_callback = nullptr)
  {
    auto request = std::make_shared<CancelRequest>();
    return async_cancel(request, std::move(cancel_callback));
  }

  std::shared_future<std::shared_ptr<CancelResponse>> async_cancel_goals_before(const rclcpp::Time &stamp,
                                                                                CancelCallback cancel_callback = nullptr)
  {
    auto request = std::make_shared<CancelRequest>();
    detail::set_stamp(request->goal_info.stamp, stamp.nanoseconds());
    return async_cancel(request, std::move(cancel_callback));
  }

  // Drops the goal's callbacks and the client's reference to it.
  void stop_callbacks(typename GoalHandle::SharedPtr goal_handle)
  {
    if (!goal_handle) return;
    goal_handle->set_feedback_callback(FeedbackCallback());
    goal_handle->set_result_callback(ResultCallback());
    std::lock_guard<std::recursive_mutex> lock(core_->mutex);
    core_->goal_handles.erase(goal_handle->get_goal_id());
  }

  void stop_callbacks(const GoalUUID &goal_id)
  {
    if (auto handle = core_->lookup(goal_id)) stop_callbacks(handle);
  }

private:
  bool known(const typename GoalHandle::SharedPtr &goal_handle)
  {
    std::lock_guard<std::recursive_mutex> lock(core_->mutex);
    return core_->goal_handles.count(goal_handle->get_goal_id()) != 0;
  }

  static void make_result_aware(const std::shared_ptr<Core> &core, typename GoalHandle::SharedPtr goal_handle)
  {
    if (goal_handle->set_result_awareness(true)) return;  // already requested
    auto request = std::make_shared<typename GetResultService::Request>();
    request->goal_id.uuid = goal_handle->get_goal_id();
    std::weak_ptr<Core> weak = core;
    try
    {
      core->result_client->async_send_request(
          request, [weak, goal_handle](typename rclcpp::Client<GetResultService>::SharedFuture response_future) {
            std::shared_ptr<typename GetResultService::Response> response;
            try
            {
              response = response_future.get();
            }
            catch (const std::exception &e)
            {
              goal_handle->invalidate(exceptions::UnawareGoalHandleError(e.what()));
              return;
            }
            WrappedResult wrapped;
            wrapped.result = std::make_shared<typename ActionT::Result>(response->result);
            wrapped.goal_id = goal_handle->get_goal_id();
            wrapped.code = static_cast<ResultCode>(response->status);
            goal_handle->set_result(wrapped);
            if (auto c = weak.lock())
            {
              std::lock_guard<std::recursive_mutex> lock(c->mutex);
              c->goal_handles.erase(goal_handle->get_goal_id());
            }
          });
    }
    catch (const std::exception &e)
    {
      goal_handle->invalidate(exceptions::UnawareGoalHandleError(e.what()));
    }
  }

  std::shared_future<std::shared_ptr<CancelResponse>> async_cancel(std::shared_ptr<CancelRequest> request,
                                                                   CancelCallback cancel_callback)
  {
    auto promise = std::make_shared<std::promise<std::shared_ptr<CancelResponse>>>();
    std::shared_future<std::shared_ptr<CancelResponse>> future(promise->get_future());
    try
    {
      core_->cancel_client->async_send_request(
          request, [promise, cancel_callback](typename rclcpp::Client<CancelGoalService>::SharedFuture response_future) {
            std::shared_ptr<CancelResponse> response;
            try
            {
              response = response_future.get();
            }
            catch (...)
            {
              promise->set_exception(std::current_exception());
              return;
            }
            promise->set_value(response);
            if (cancel_callback) cancel_callback(response);
          });
    }
    catch (...)
    {
      try { promise->set_exception(std::current_exception()); } catch (...) {}
    }
    return future;
  }

  std::shared_ptr<Core> core_;
};
} // namespace rclcpp_action

#endif // RCLCPP_ACTION__CLIENT_HPP_
