#pragma once

#include "rclcpp/subscription.hpp"
#include "rclcpp/serialized_message.hpp"

namespace rclcpp
{
#if defined(LWRCL_HAS_GENERIC_TOPICS) || defined(LWRCL_NATIVE_IPC)
  using GenericSubscription = ::lwrcl::GenericSubscription;
#endif
} // namespace rclcpp
