#pragma once

// LWRCL nodes own their parameter services. Configure them with
// NodeOptions::start_parameter_services() before constructing the node.
// There is no separately constructed rclcpp::ParameterService.
#include "rclcpp/node_options.hpp"
