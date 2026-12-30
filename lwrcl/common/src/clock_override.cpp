#include "clock_time_duration.hpp"

namespace lwrcl
{
  JumpHandler::SharedPtr Clock::create_jump_callback(JumpHandler::pre_callback_t pre_callback,
                                                     JumpHandler::post_callback_t post_callback,
                                                     const rcl_jump_threshold_t &threshold)
  {
    auto handler = std::make_shared<JumpHandler>(std::move(pre_callback), std::move(post_callback), threshold);
    if (ros_state_)
    {
      std::lock_guard<std::mutex> lock(ros_state_->mutex);
      ros_state_->jump_handlers.push_back(handler);
    }
    return handler;
  }

  namespace
  {
    // LWRCL accepts negative nanosecond timestamps. A jump across zero may
    // exceed the range of rcl_duration_t even though both endpoints fit.
    int64_t jump_delta(int64_t to, int64_t from)
    {
      if (from < 0 && to > INT64_MAX + from) return INT64_MAX;
      if (from > 0 && to < INT64_MIN + from) return INT64_MIN;
      return to - from;
    }

    int64_t system_now_ns()
    {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(
                 std::chrono::system_clock::now().time_since_epoch())
          .count();
    }

    // Runs the jump handlers around change(): pre callbacks, change, post callbacks.
    template <class Change>
    void with_jump_callbacks(detail::RosTimeState &state, const rcl_time_jump_t &jump, Change change)
    {
      const auto handlers = detail::jump_handlers_for(state, jump);
      for (const auto &h : handlers)
        if (h->pre_callback) h->pre_callback();
      change();
      for (const auto &h : handlers)
        if (h->post_callback) h->post_callback(jump);
    }
  } // namespace

  void Clock::enable_ros_time_override()
  {
    if (!ros_state_)
    {
      throw std::runtime_error("ROS time override requires a ROS_TIME clock");
    }
    std::function<void()> callback;
    if (ros_state_->active.load(std::memory_order_acquire)) return;
    rcl_time_jump_t jump;
    jump.clock_change = RCL_ROS_TIME_ACTIVATED;
    jump.delta.nanoseconds = -system_now_ns();
    bool changed = false;
    with_jump_callbacks(*ros_state_, jump, [&]() {
      std::lock_guard<std::mutex> lock(ros_state_->mutex);
      if (ros_state_->active.load(std::memory_order_acquire)) return;
      // Like rclcpp: simulation time reads zero until the first /clock message.
      ros_state_->nanoseconds.store(0, std::memory_order_release);
      ros_state_->active.store(true, std::memory_order_release);
      callback = ros_state_->on_update;
      ros_state_->source_changes.fetch_add(1, std::memory_order_release);
      changed = true;
    });
    if (!changed) return;
    ros_state_->cv.notify_all();
    if (callback) callback();
  }

  void Clock::disable_ros_time_override()
  {
    if (!ros_state_)
    {
      return;
    }
    std::function<void()> callback;
    if (!ros_state_->active.load(std::memory_order_acquire)) return;
    rcl_time_jump_t jump;
    jump.clock_change = RCL_ROS_TIME_DEACTIVATED;
    jump.delta.nanoseconds = jump_delta(system_now_ns(), ros_state_->nanoseconds.load(std::memory_order_acquire));
    bool changed = false;
    with_jump_callbacks(*ros_state_, jump, [&]() {
      std::lock_guard<std::mutex> lock(ros_state_->mutex);
      if (!ros_state_->active.exchange(false, std::memory_order_acq_rel)) return;
      callback = ros_state_->on_update;
      ros_state_->source_changes.fetch_add(1, std::memory_order_release);
      changed = true;
    });
    if (!changed) return;
    ros_state_->cv.notify_all();
    if (callback) callback();
  }

  void Clock::set_ros_time_override(const Time &time)
  {
    if (!ros_state_)
    {
      throw std::runtime_error("ROS time override requires a ROS_TIME clock");
    }
    std::function<void()> callback;
    auto store = [&]() {
      std::lock_guard<std::mutex> lock(ros_state_->mutex);
      ros_state_->nanoseconds.store(time.nanoseconds(), std::memory_order_release);
      callback = ros_state_->on_update;
    };
    // Jumps are reported only while the override is active (as rcl), and only when a handler
    // exists, so a /clock update without handlers costs no more than before.
    bool has_handlers = false;
    {
      std::lock_guard<std::mutex> lock(ros_state_->mutex);
      has_handlers = !ros_state_->jump_handlers.empty();
    }
    if (has_handlers && ros_state_->active.load(std::memory_order_acquire))
    {
      rcl_time_jump_t jump;
      jump.clock_change = RCL_ROS_TIME_NO_CHANGE;
      jump.delta.nanoseconds = jump_delta(time.nanoseconds(), ros_state_->nanoseconds.load(std::memory_order_acquire));
      with_jump_callbacks(*ros_state_, jump, store);
    }
    else
    {
      store();
    }
    ros_state_->cv.notify_all();
    if (callback) callback();
  }
} // namespace lwrcl
