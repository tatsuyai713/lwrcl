// rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface (ROS 2 Jazzy API). Header-only.
#ifndef RCLCPP_LIFECYCLE__NODE_INTERFACES__LIFECYCLE_NODE_INTERFACE_HPP_
#define RCLCPP_LIFECYCLE__NODE_INTERFACES__LIFECYCLE_NODE_INTERFACE_HPP_

#include <cstdint>

#if __has_include("lifecycle_msgs/msg/transition.hpp")
#include "lifecycle_msgs/msg/transition.hpp"
#endif
#include "rclcpp_lifecycle/state.hpp"
#include "rclcpp_lifecycle/visibility_control.h"

#if defined(_WIN32)
#pragma push_macro("ERROR")
#undef ERROR
#endif

namespace rclcpp_lifecycle
{
namespace node_interfaces
{
// Interface class for a managed node: the callbacks of the transitions of the ROS 2 lifecycle state
// machine (http://design.ros2.org/articles/node_lifecycle.html). Every callback returns SUCCESS by
// default (after an ERROR, on_error() then takes the node back to unconfigured).
class LifecycleNodeInterface
{
protected:
  LifecycleNodeInterface() {}

public:
  // The values of lifecycle_msgs::msg::Transition::TRANSITION_CALLBACK_{SUCCESS,FAILURE,ERROR}.
  enum class CallbackReturn : uint8_t
  {
    SUCCESS = 97,
    FAILURE = 98,
    ERROR = 99
  };

  virtual CallbackReturn on_configure(const State &previous_state)
  {
    (void)previous_state;
    return CallbackReturn::SUCCESS;
  }
  virtual CallbackReturn on_cleanup(const State &previous_state)
  {
    (void)previous_state;
    return CallbackReturn::SUCCESS;
  }
  virtual CallbackReturn on_shutdown(const State &previous_state)
  {
    (void)previous_state;
    return CallbackReturn::SUCCESS;
  }
  virtual CallbackReturn on_activate(const State &previous_state)
  {
    (void)previous_state;
    return CallbackReturn::SUCCESS;
  }
  virtual CallbackReturn on_deactivate(const State &previous_state)
  {
    (void)previous_state;
    return CallbackReturn::SUCCESS;
  }
  virtual CallbackReturn on_error(const State &previous_state)
  {
    (void)previous_state;
    return CallbackReturn::SUCCESS;
  }

  virtual ~LifecycleNodeInterface() {}
};
} // namespace node_interfaces
} // namespace rclcpp_lifecycle

#if defined(_WIN32)
#pragma pop_macro("ERROR")
#endif

#endif // RCLCPP_LIFECYCLE__NODE_INTERFACES__LIFECYCLE_NODE_INTERFACE_HPP_
