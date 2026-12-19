#pragma once

#include "rclcpp/detail/entity_bases.hpp"
#include "rclcpp/callback_group.hpp"
#include "rclcpp/future_return_code.hpp"

namespace rclcpp
{
  template <typename T>
  using Client = ::lwrcl::Client<T>;
} // namespace rclcpp
