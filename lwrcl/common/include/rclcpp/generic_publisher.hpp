#pragma once

#include "rclcpp/publisher.hpp"
#include "rclcpp/serialized_message.hpp"

namespace rclcpp
{
#if defined(LWRCL_HAS_GENERIC_TOPICS) || defined(LWRCL_NATIVE_IPC)
  using GenericPublisher = ::lwrcl::GenericPublisher;
#endif
} // namespace rclcpp
