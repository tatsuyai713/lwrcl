#pragma once

#include "core/future.hpp"

namespace rclcpp
{
  using FutureBase = lwrcl::FutureBase;
  template <typename T>
  using TypedFuture = ::lwrcl::TypedFuture<T>;
  using FutureReturnCode = lwrcl::FutureReturnCode;
} // namespace rclcpp
