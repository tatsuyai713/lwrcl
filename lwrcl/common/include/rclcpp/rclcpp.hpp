#pragma once

#include "lwrcl.hpp"

#include "rmw/rmw.h"
#if __has_include("builtin_interfaces/msg/time.hpp")
#include "builtin_interfaces/msg/time.hpp"
#endif
#if __has_include("builtin_interfaces/msg/duration.hpp")
#include "builtin_interfaces/msg/duration.hpp"
#endif
#if defined(LWRCL_NATIVE_IPC) && !defined(LWRCL_NATIVE_RUNTIME)
#error "Native requires the standalone native runtime and IDL. Do not mix middleware headers."
#endif
#include "rclcpp/macros.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/rate.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/utilities.hpp"
#include "rclcpp/executors.hpp"
#ifndef LWRCL_ZENOH_PICO
#include "rclcpp/serialization.hpp"
#include "rclcpp/generic_publisher.hpp"
#include "rclcpp/generic_subscription.hpp"
#include "rclcpp/wait_set.hpp"
#ifdef LWRCL_CORE_NODE_INTERFACES_HPP_
#include "rclcpp/create_publisher.hpp"
#include "rclcpp/create_subscription.hpp"
#include "rclcpp/create_service.hpp"
#include "rclcpp/create_client.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/expand_topic_or_service_name.hpp"
#include "rclcpp/time_source.hpp"
#endif
#if LWRCL_HAS_PARAMETER_SERVICES
// As rclcpp.hpp: the parameter clients and the parameter event handler.
#include "rclcpp/parameter_client.hpp"
#include "rclcpp/parameter_event_handler.hpp"
#endif
#endif // LWRCL_ZENOH_PICO
