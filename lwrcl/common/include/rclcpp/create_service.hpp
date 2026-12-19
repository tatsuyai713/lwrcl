#pragma once

#include "rclcpp/node.hpp"

#ifdef LWRCL_CORE_NODE_INTERFACES_HPP_
namespace rclcpp
{
  template <typename ServiceT, typename CallbackT>
  auto create_service(std::shared_ptr<node_interfaces::NodeBaseInterface> node_base,
                      std::shared_ptr<node_interfaces::NodeServicesInterface> node_services,
                      const std::string &service_name, CallbackT &&callback, const rclcpp::QoS &qos,
                      rclcpp::CallbackGroup::SharedPtr group)
  {
    (void)node_base;
    return node_services->lwrcl_node().template create_service<ServiceT>(service_name, std::forward<CallbackT>(callback),
                                                                         qos, group);
  }
} // namespace rclcpp
#endif
