#ifndef RCLCPP_QOS_HPP_
#define RCLCPP_QOS_HPP_

#include "qos.hpp"

namespace rclcpp
{
  using QoS = lwrcl::QoS;
  using QoSInitialization = lwrcl::QoSInitialization;
  using KeepLast = lwrcl::KeepLast;
  using KeepAll = lwrcl::KeepAll;
  using HistoryPolicy = lwrcl::QoS::HistoryPolicy;
  using ReliabilityPolicy = lwrcl::QoS::ReliabilityPolicy;
  using DurabilityPolicy = lwrcl::QoS::DurabilityPolicy;
  using LivelinessPolicy = lwrcl::QoS::LivelinessPolicy;
  using SensorDataQoS = lwrcl::SensorDataQoS;
  using SystemDefaultsQoS = lwrcl::SystemDefaultsQoS;
  using ServicesQoS = lwrcl::ServicesQoS;
  using ParametersQoS = lwrcl::ParametersQoS;
  using ParameterEventsQoS = lwrcl::ParameterEventsQoS;
  using BestEffortQoS = lwrcl::BestEffortQoS;
  using ReliableQoS = lwrcl::ReliableQoS;
} // namespace rclcpp

#endif // RCLCPP_QOS_HPP_
