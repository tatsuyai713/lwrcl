#pragma once

#include "rclcpp/node.hpp"

namespace rclcpp
{
  namespace detail
  {
    // The lwrcl::Node behind a node-like argument: a node (pointer, shared pointer, reference), a
    // class with get_node_base_interface() (e.g. a LifecycleNode), or a node interface.
    template <class NodeT>
    lwrcl::Node &node_core(NodeT &&node)
    {
      auto &n = lwrcl::node_interfaces::detail::deref(std::forward<NodeT>(node));
      using N = std::decay_t<decltype(n)>;
      if constexpr (std::is_base_of_v<lwrcl::Node, N>) return n;
      else if constexpr (std::is_base_of_v<lwrcl::node_interfaces::NodeInterfaceBase, N>) return n.lwrcl_node();
      else return n.get_node_base_interface()->lwrcl_node();
    }
  } // namespace detail
} // namespace rclcpp
