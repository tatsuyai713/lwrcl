#ifndef RCL_INTERFACES__MSG__LIST_PARAMETERS_RESULT_HPP
#define RCL_INTERFACES__MSG__LIST_PARAMETERS_RESULT_HPP

#include <memory>
#include <string>
#include <vector>

// rcl_interfaces/msg/ListParametersResult as LWRCL's parameter API returns it (Node::list_parameters(),
// AsyncParametersClient::list_parameters()). Not a topic type; the parameter services carry it in
// LWRCL's own wire types. Remove this file if the message libraries ever generate ListParametersResult.
namespace rcl_interfaces
{
  namespace msg
  {
    class ListParametersResult
    {
    public:
      using SharedPtr = std::shared_ptr<ListParametersResult>;
      using ConstSharedPtr = std::shared_ptr<const ListParametersResult>;
      using UniquePtr = std::unique_ptr<ListParametersResult>;
      std::vector<std::string> names;
      std::vector<std::string> prefixes;
      bool operator==(const ListParametersResult &other) const
      {
        return names == other.names && prefixes == other.prefixes;
      }
      bool operator!=(const ListParametersResult &other) const { return !(*this == other); }
    };
  } // namespace msg
} // namespace rcl_interfaces

#endif // RCL_INTERFACES__MSG__LIST_PARAMETERS_RESULT_HPP
