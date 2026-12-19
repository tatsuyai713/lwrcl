// rclcpp_action/rclcpp_action.hpp for LWRCL: ROS 2 Jazzy's rclcpp_action API on LWRCL nodes,
// wire-compatible with rcl_action (see server.hpp). Needs the action's umbrella type
// (e.g. example_interfaces::action::Fibonacci with Goal/Result/Feedback/Impl), which the data-types
// generator writes (add_interface_umbrellas.sh).
#ifndef RCLCPP_ACTION__RCLCPP_ACTION_HPP_
#define RCLCPP_ACTION__RCLCPP_ACTION_HPP_

#include "rclcpp_action/types.hpp"
#ifdef LWRCL_FAST_DDS_HEADER_HPP_
#include "rclcpp_action/fastdds_type_support.hpp"
#endif
#include "rclcpp_action/exceptions.hpp"
#include "rclcpp_action/server.hpp"
#include "rclcpp_action/client.hpp"
#include "rclcpp_action/create_server.hpp"
#include "rclcpp_action/create_client.hpp"

#endif // RCLCPP_ACTION__RCLCPP_ACTION_HPP_
