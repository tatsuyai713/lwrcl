#pragma once

#include "../rate.hpp"
#include "rclcpp/clock.hpp"

namespace rclcpp
{
  using Rate = lwrcl::Rate;
  using WallRate = lwrcl::WallRate;
  template <class ChronoClock = std::chrono::high_resolution_clock>
  using GenericRate = lwrcl::GenericRate<ChronoClock>;
} // namespace rclcpp
