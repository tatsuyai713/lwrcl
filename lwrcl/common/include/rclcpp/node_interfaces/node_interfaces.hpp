#pragma once

#include "rclcpp/node_interfaces/get_node_base_interface.hpp"
#include "rclcpp/node_interfaces/get_node_clock_interface.hpp"
#include "rclcpp/node_interfaces/get_node_graph_interface.hpp"
#include "rclcpp/node_interfaces/get_node_logging_interface.hpp"
#include "rclcpp/node_interfaces/get_node_parameters_interface.hpp"
#include "rclcpp/node_interfaces/get_node_services_interface.hpp"
#include "rclcpp/node_interfaces/get_node_time_source_interface.hpp"
#include "rclcpp/node_interfaces/get_node_timers_interface.hpp"
#include "rclcpp/node_interfaces/get_node_topics_interface.hpp"
#include "rclcpp/node_interfaces/get_node_type_descriptions_interface.hpp"
#include "rclcpp/node_interfaces/get_node_waitables_interface.hpp"

namespace rclcpp::node_interfaces
{
  using lwrcl::node_interfaces::NodeInterfaces;
  using lwrcl::node_interfaces::NodeInterfaceBase;
} // namespace rclcpp::node_interfaces
