// rclcpp_action/create_client.hpp for LWRCL (ROS 2 Jazzy API).
#ifndef RCLCPP_ACTION__CREATE_CLIENT_HPP_
#define RCLCPP_ACTION__CREATE_CLIENT_HPP_

#include <memory>
#include <string>

#include "rclcpp_action/client.hpp"

namespace rclcpp_action
{
// node: as for create_server().
template <typename ActionT, typename NodeT>
typename Client<ActionT>::SharedPtr create_client(
    NodeT node, const std::string &name, rclcpp::CallbackGroup::SharedPtr group = nullptr,
    const rcl_action_client_options_t &options = rcl_action_client_get_default_options())
{
  (void)options;
  return std::make_shared<Client<ActionT>>(detail::resolve_node(node), name, std::move(group));
}

// The node-interfaces form: the interfaces must belong to an rclcpp::Node (the base interface is used).
template <typename ActionT, typename BaseT, typename GraphT, typename LoggingT, typename WaitablesT>
typename Client<ActionT>::SharedPtr create_client(
    BaseT node_base_interface, GraphT /*node_graph_interface*/, LoggingT /*node_logging_interface*/,
    WaitablesT /*node_waitables_interface*/, const std::string &name, rclcpp::CallbackGroup::SharedPtr group = nullptr,
    const rcl_action_client_options_t &options = rcl_action_client_get_default_options())
{
  (void)options;
  return std::make_shared<Client<ActionT>>(detail::resolve_node(node_base_interface), name, std::move(group));
}
} // namespace rclcpp_action

#endif // RCLCPP_ACTION__CREATE_CLIENT_HPP_
