#pragma once

#include "rclcpp/detail/node_core.hpp"

namespace rclcpp
{
  template <typename MessageT, typename NodeT, typename... Options>
  std::shared_ptr<rclcpp::Publisher<MessageT>> create_publisher(NodeT &&node, const std::string &topic_name,
                                                                const rclcpp::QoS &qos, Options &&...options)
  {
    return detail::node_core(std::forward<NodeT>(node))
        .template create_publisher<MessageT>(topic_name, qos, std::forward<Options>(options)...);
  }
} // namespace rclcpp
