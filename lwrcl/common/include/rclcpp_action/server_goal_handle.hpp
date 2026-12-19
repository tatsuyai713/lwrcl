#pragma once

#include "rclcpp_action/types.hpp"
#include <future>
#include <mutex>

namespace rclcpp_action
{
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
class ServerCore;
}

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
} // namespace rclcpp_action
