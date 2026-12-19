#pragma once

#include "rclcpp/time.hpp"

namespace rclcpp
{
  using Clock = lwrcl::Clock;
  using ClockType = lwrcl::ClockType;
  using JumpHandler = lwrcl::JumpHandler;
} // namespace rclcpp
