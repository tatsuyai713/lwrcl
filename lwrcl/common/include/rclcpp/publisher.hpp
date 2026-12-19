#pragma once

#include "lwrcl.hpp"
#include "rclcpp/callback_group.hpp"

namespace rclcpp
{
  template <typename MessageType>
  using Publisher = ::lwrcl::Publisher<MessageType>;
} // namespace rclcpp

#ifndef LWRCL_ZENOH_PICO
#include "rclcpp/detail/entity_bases.hpp"

namespace rclcpp
{
  template <typename MessageType>
  using LoanedMessage = ::lwrcl::LoanedMessage<MessageType>;
} // namespace rclcpp
#endif
