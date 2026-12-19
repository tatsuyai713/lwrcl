#ifndef RCL_INTERFACES__MSG__FLOATING_POINT_RANGE_HPP
#define RCL_INTERFACES__MSG__FLOATING_POINT_RANGE_HPP

#include <memory>

// rcl_interfaces/msg/FloatingPointRange as LWRCL's parameter API uses it (not a topic type).
namespace rcl_interfaces
{
  namespace msg
  {
    class FloatingPointRange
    {
    public:
      using SharedPtr = std::shared_ptr<FloatingPointRange>;
      double from_value = 0.0;
      double to_value = 0.0;
      double step = 0.0;
    };
  } // namespace msg
} // namespace rcl_interfaces

#endif // RCL_INTERFACES__MSG__FLOATING_POINT_RANGE_HPP
