// rclcpp_action/create_server.hpp for LWRCL (ROS 2 Jazzy API).
#ifndef RCLCPP_ACTION__CREATE_SERVER_HPP_
#define RCLCPP_ACTION__CREATE_SERVER_HPP_

#include <memory>
#include <string>

#include "rclcpp_action/server.hpp"

namespace rclcpp_action
{
// node: an rclcpp::Node (or derived) by shared or raw pointer (e.g. `this` in a node's constructor),
// or anything with get_node_base_interface() such as an rclcpp_lifecycle::LifecycleNode.
template <typename ActionT, typename NodeT>
typename Server<ActionT>::SharedPtr create_server(
    NodeT node, const std::string &name, typename Server<ActionT>::GoalCallback handle_goal,
    typename Server<ActionT>::CancelCallback handle_cancel, typename Server<ActionT>::AcceptedCallback handle_accepted,
    const rcl_action_server_options_t &options = rcl_action_server_get_default_options(),
    rclcpp::CallbackGroup::SharedPtr group = nullptr)
{
  return std::make_shared<Server<ActionT>>(detail::resolve_node(node), name, options, std::move(handle_goal),
                                           std::move(handle_cancel), std::move(handle_accepted), std::move(group));
}

// The node-interfaces form: the interfaces must belong to an rclcpp::Node (the base interface is used).
template <typename ActionT, typename BaseT, typename ClockT, typename LoggingT, typename WaitablesT>
typename Server<ActionT>::SharedPtr create_server(
    BaseT node_base_interface, ClockT /*node_clock_interface*/, LoggingT /*node_logging_interface*/,
    WaitablesT /*node_waitables_interface*/, const std::string &name,
    typename Server<ActionT>::GoalCallback handle_goal, typename Server<ActionT>::CancelCallback handle_cancel,
    typename Server<ActionT>::AcceptedCallback handle_accepted,
    const rcl_action_server_options_t &options = rcl_action_server_get_default_options(),
    rclcpp::CallbackGroup::SharedPtr group = nullptr)
{
  return std::make_shared<Server<ActionT>>(detail::resolve_node(node_base_interface), name, options,
                                           std::move(handle_goal), std::move(handle_cancel),
                                           std::move(handle_accepted), std::move(group));
}
} // namespace rclcpp_action

#endif // RCLCPP_ACTION__CREATE_SERVER_HPP_
