#pragma once

#include "lwrcl.hpp"
#include "rclcpp/callback_group.hpp"

namespace rclcpp
{
  template <typename MessageType>
  using Subscription = ::lwrcl::Subscription<MessageType>;
} // namespace rclcpp

#ifndef LWRCL_ZENOH_PICO
#include "rclcpp/detail/entity_bases.hpp"

namespace rclcpp
{
  template <typename MessageType>
  using LoanedSubscriptionMessage = ::lwrcl::LoanedSubscriptionMessage<MessageType>;
  using MessageInfo = lwrcl::MessageInfo;
} // namespace rclcpp
#endif
