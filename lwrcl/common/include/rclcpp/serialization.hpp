#pragma once

#include "lwrcl.hpp"
#include "rclcpp/serialized_message.hpp"

namespace rclcpp
{
  template <typename T>
  using Serialization = ::lwrcl::Serialization<T>;
} // namespace rclcpp
