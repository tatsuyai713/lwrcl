#pragma once

#include "rclcpp/node.hpp"

#ifdef LWRCL_CORE_NODE_INTERFACES_HPP_
namespace rclcpp
{
  template <typename ServiceT>
  auto create_client(std::shared_ptr<node_interfaces::NodeBaseInterface> node_base,
                     std::shared_ptr<node_interfaces::NodeGraphInterface> node_graph,
                     std::shared_ptr<node_interfaces::NodeServicesInterface> node_services,
                     const std::string &service_name, const rclcpp::QoS &qos = rclcpp::ServicesQoS(),
                     rclcpp::CallbackGroup::SharedPtr group = nullptr)
  {
    (void)node_base;
    (void)node_graph;
    return node_services->lwrcl_node().template create_client<ServiceT>(service_name, qos, group);
  }
} // namespace rclcpp
#endif
