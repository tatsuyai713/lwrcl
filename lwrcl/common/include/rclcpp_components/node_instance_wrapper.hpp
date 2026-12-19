// rclcpp_components::NodeInstanceWrapper, as in rclcpp_components.
#pragma once

#include <functional>
#include <memory>
#include <utility>

#include "rclcpp/rclcpp.hpp"

namespace rclcpp_components
{
  class NodeInstanceWrapper
  {
  public:
    using NodeBaseInterfaceGetter = std::function<rclcpp::node_interfaces::NodeBaseInterface::SharedPtr(const std::shared_ptr<void> &)>;

    NodeInstanceWrapper() : node_instance_(nullptr) {}
    NodeInstanceWrapper(std::shared_ptr<void> node_instance, NodeBaseInterfaceGetter node_base_interface_getter)
      : node_instance_(std::move(node_instance)), node_base_interface_getter_(std::move(node_base_interface_getter)) {}

    const std::shared_ptr<void> get_node_instance() const { return node_instance_; }
    rclcpp::node_interfaces::NodeBaseInterface::SharedPtr get_node_base_interface() { return node_base_interface_getter_(node_instance_); }

  private:
    std::shared_ptr<void> node_instance_;
    NodeBaseInterfaceGetter node_base_interface_getter_;
  };
} // namespace rclcpp_components
