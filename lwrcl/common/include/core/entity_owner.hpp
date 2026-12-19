#pragma once

#include <type_traits>
#include <utility>

namespace lwrcl::detail
{
  // The node that owns the entities a node creates: the parent of an rclcpp sub-node
  // (Node::create_sub_node()), else the node itself. Backends without sub-nodes use the node.
  template <class Node, class = void>
  struct has_entity_owner : std::false_type
  {
  };
  template <class Node>
  struct has_entity_owner<Node, std::void_t<decltype(std::declval<Node &>().lwrcl_entity_owner())>> : std::true_type
  {
  };
  template <class Node>
  Node &entity_owner(Node &node)
  {
    if constexpr (has_entity_owner<Node>::value) return node.lwrcl_entity_owner();
    else return node;
  }
} // namespace lwrcl::detail
