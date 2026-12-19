#pragma once

#include "rclcpp/detail/node_core.hpp"

namespace rclcpp
{
  template <typename MessageT, typename NodeT, typename CallbackT, typename... Options>
  std::shared_ptr<rclcpp::Subscription<MessageT>> create_subscription(NodeT &&node, const std::string &topic_name,
                                                                      const rclcpp::QoS &qos, CallbackT &&callback,
                                                                      Options &&...options)
  {
    return detail::node_core(std::forward<NodeT>(node))
        .template create_subscription<MessageT>(topic_name, qos, std::forward<CallbackT>(callback),
                                                std::forward<Options>(options)...);
  }
} // namespace rclcpp
