#pragma once

#include "rclcpp_action/types.hpp"
#include <future>
#include <mutex>
#include "rclcpp_action/exceptions.hpp"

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
} // namespace rclcpp_action
