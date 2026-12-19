#pragma once

#include "../parameter.hpp"

namespace rclcpp
{
  using ParameterType = lwrcl::ParameterType;
  using lwrcl::PARAMETER_NOT_SET;
  using lwrcl::PARAMETER_BOOL;
  using lwrcl::PARAMETER_INTEGER;
  using lwrcl::PARAMETER_DOUBLE;
  using lwrcl::PARAMETER_STRING;
  using lwrcl::PARAMETER_BYTE_ARRAY;
  using lwrcl::PARAMETER_BOOL_ARRAY;
  using lwrcl::PARAMETER_INTEGER_ARRAY;
  using lwrcl::PARAMETER_DOUBLE_ARRAY;
  using lwrcl::PARAMETER_STRING_ARRAY;
  using ParameterTypeException = lwrcl::ParameterTypeException;
  using ParameterValue = lwrcl::ParameterValue;
  using lwrcl::to_string; // to_string(ParameterType), to_string(const ParameterValue &)
  namespace exceptions = lwrcl::exceptions;
} // namespace rclcpp
