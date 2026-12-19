#pragma once

#include "../timer.hpp"
#include "rclcpp/clock.hpp"

namespace rclcpp
{
  using TimerBase = lwrcl::TimerBase;
  template <typename CallbackT = std::function<void()>>
  using WallTimer = lwrcl::WallTimer<CallbackT>;
  // rclcpp::GenericTimer<CallbackT>: LWRCL has one timer class.
  template <typename CallbackT>
  using GenericTimer = lwrcl::TimerBase;
} // namespace rclcpp
