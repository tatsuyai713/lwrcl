#pragma once

#include "core/names.hpp"

namespace rclcpp
{
  inline std::string expand_topic_or_service_name(const std::string &name, const std::string &node_name,
                                                  const std::string &namespace_, bool is_service = false)
  {
    lwrcl::core::validate_node_name(node_name);
    lwrcl::core::validate_namespace(namespace_);
    return lwrcl::core::expand_topic_name(name, node_name, namespace_, is_service);
  }
} // namespace rclcpp
