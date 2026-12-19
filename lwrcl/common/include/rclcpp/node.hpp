#pragma once

#include "lwrcl.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp/timer.hpp"
#include "rclcpp/logger.hpp"

namespace rclcpp
{
  using Node = lwrcl::Node;
} // namespace rclcpp

#ifndef LWRCL_ZENOH_PICO
#include "rclcpp/node_options.hpp"
#include "rclcpp/node_interfaces/node_base_interface.hpp"
#include "rclcpp/client.hpp"
#include "rclcpp/service.hpp"

namespace rclcpp
{
#ifndef LWRCL_NATIVE_IPC
  using DomainParticipant = lwrcl::DomainParticipant;
#endif
  namespace node_interfaces
  {
    using lwrcl::node_interfaces::PreSetParametersCallbackHandle;
    using lwrcl::node_interfaces::OnSetParametersCallbackHandle;
    using lwrcl::node_interfaces::PostSetParametersCallbackHandle;
  }
} // namespace rclcpp
#endif

#ifdef LWRCL_CORE_NODE_INTERFACES_HPP_
#include "rclcpp/event.hpp"
#include "rclcpp/node_interfaces/node_interfaces.hpp"
#endif
