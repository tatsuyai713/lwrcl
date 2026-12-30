#pragma once

#include "../qos.hpp"
#include "rclcpp/duration.hpp"

namespace rclcpp
{
  using QoS = lwrcl::QoS;
  using HistoryPolicy = lwrcl::QoS::HistoryPolicy;
  using ReliabilityPolicy = lwrcl::QoS::ReliabilityPolicy;
  using DurabilityPolicy = lwrcl::QoS::DurabilityPolicy;
  using LivelinessPolicy = lwrcl::QoS::LivelinessPolicy;
  using SensorDataQoS = lwrcl::SensorDataQoS;
  using ClockQoS = lwrcl::ClockQoS;
  using SystemDefaultsQoS = lwrcl::SystemDefaultsQoS;
  using ServicesQoS = lwrcl::ServicesQoS;
  using ParametersQoS = lwrcl::ParametersQoS;
  using ParameterEventsQoS = lwrcl::ParameterEventsQoS;
  using BestEffortQoS = lwrcl::BestEffortQoS;
  using ReliableQoS = lwrcl::ReliableQoS;
  using QoSInitialization = lwrcl::QoSInitialization;
  using lwrcl::KeepAll;
  using lwrcl::KeepLast;
  using RosoutQoS = lwrcl::RosoutQoS;
  using BestAvailableQoS = lwrcl::BestAvailableQoS;
  using QoSCompatibility = lwrcl::QoSCompatibility;
  using QoSCheckCompatibleResult = lwrcl::QoSCheckCompatibleResult;
  using lwrcl::qos_check_compatible;
  using lwrcl::qos_policy_name_from_kind;
} // namespace rclcpp
