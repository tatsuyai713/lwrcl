#ifndef RCL_INTERFACES__MSG__INTEGER_RANGE_HPP
#define RCL_INTERFACES__MSG__INTEGER_RANGE_HPP

#include <cstdint>
#include <memory>

// rcl_interfaces/msg/IntegerRange as LWRCL's parameter API uses it (not a topic type).
namespace rcl_interfaces
{
  namespace msg
  {
    class IntegerRange
    {
    public:
      using SharedPtr = std::shared_ptr<IntegerRange>;
      int64_t from_value = 0;
      int64_t to_value = 0;
      uint64_t step = 0;
    };
  } // namespace msg
} // namespace rcl_interfaces

#endif // RCL_INTERFACES__MSG__INTEGER_RANGE_HPP
