#pragma once

#include "rclcpp/detail/entity_bases.hpp"
#include "rclcpp/callback_group.hpp"

namespace rclcpp
{
  template <typename T>
  using Service = ::lwrcl::Service<T>;
} // namespace rclcpp
