#ifndef RCL_INTERFACES__MSG__PARAMETER_DESCRIPTOR_HPP
#define RCL_INTERFACES__MSG__PARAMETER_DESCRIPTOR_HPP

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rcl_interfaces/msg/floating_point_range.hpp"
#include "rcl_interfaces/msg/integer_range.hpp"

// rcl_interfaces/msg/ParameterDescriptor as LWRCL's parameter API uses it (not a topic type).
// LWRCL enforces read_only, dynamic_typing and the first range (without step).
namespace rcl_interfaces
{
  namespace msg
  {
    class ParameterDescriptor
    {
    public:
      using SharedPtr = std::shared_ptr<ParameterDescriptor>;
      using ConstSharedPtr = std::shared_ptr<const ParameterDescriptor>;
      std::string name;
      uint8_t type = 0;
      std::string description;
      std::string additional_constraints;
      bool read_only = false;
      bool dynamic_typing = false;
      std::vector<FloatingPointRange> floating_point_range;
      std::vector<IntegerRange> integer_range;
    };
  } // namespace msg
} // namespace rcl_interfaces

#endif // RCL_INTERFACES__MSG__PARAMETER_DESCRIPTOR_HPP
