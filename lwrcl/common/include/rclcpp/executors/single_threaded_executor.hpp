#pragma once

#include "lwrcl.hpp"

namespace rclcpp::executors
{
  using SingleThreadedExecutor = lwrcl::executors::SingleThreadedExecutor;
#ifdef LWRCL_HAS_EXECUTOR_BASE
  using StaticSingleThreadedExecutor = lwrcl::executors::StaticSingleThreadedExecutor;
#endif
} // namespace rclcpp::executors
