#ifndef RCL_INTERFACES__MSG__PARAMETER_TYPE_HPP
#define RCL_INTERFACES__MSG__PARAMETER_TYPE_HPP

#include <cstdint>
#include <memory>

// rcl_interfaces/msg/ParameterType: the constants of the parameter type field (not a topic type).
namespace rcl_interfaces
{
  namespace msg
  {
    class ParameterType
    {
    public:
      using SharedPtr = std::shared_ptr<ParameterType>;
      static constexpr uint8_t PARAMETER_NOT_SET = 0;
      static constexpr uint8_t PARAMETER_BOOL = 1;
      static constexpr uint8_t PARAMETER_INTEGER = 2;
      static constexpr uint8_t PARAMETER_DOUBLE = 3;
      static constexpr uint8_t PARAMETER_STRING = 4;
      static constexpr uint8_t PARAMETER_BYTE_ARRAY = 5;
      static constexpr uint8_t PARAMETER_BOOL_ARRAY = 6;
      static constexpr uint8_t PARAMETER_INTEGER_ARRAY = 7;
      static constexpr uint8_t PARAMETER_DOUBLE_ARRAY = 8;
      static constexpr uint8_t PARAMETER_STRING_ARRAY = 9;
    };
  } // namespace msg
} // namespace rcl_interfaces

#endif // RCL_INTERFACES__MSG__PARAMETER_TYPE_HPP
