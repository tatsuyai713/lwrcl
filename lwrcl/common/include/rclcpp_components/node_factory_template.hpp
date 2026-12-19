// rclcpp_components::NodeFactoryTemplate, as in rclcpp_components: makes a NodeT from
// (const rclcpp::NodeOptions &).
#pragma once

#include <memory>

#include "rclcpp_components/node_factory.hpp"

namespace rclcpp_components
{
  template <typename NodeT>
  class NodeFactoryTemplate : public NodeFactory
  {
  public:
    NodeFactoryTemplate() = default;
    virtual ~NodeFactoryTemplate() = default;

    NodeInstanceWrapper create_node_instance(const rclcpp::NodeOptions &options) override
    {
      auto node = std::make_shared<NodeT>(options);
      return NodeInstanceWrapper(node, [](const std::shared_ptr<void> &n) { return std::static_pointer_cast<NodeT>(n)->get_node_base_interface(); });
    }

  };
} // namespace rclcpp_components
