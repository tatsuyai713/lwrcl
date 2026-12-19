#pragma once

// rclcpp::exceptions (rclcpp/exceptions/exceptions.hpp) other than the parameter exceptions, which
// parameter.hpp declares. rclcpp::exceptions names lwrcl::exceptions, so both sets are found there.
// LWRCL has no rcl error state: RCLErrorBase carries a return code and a message only.

#include <cstddef>
#include <new>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace lwrcl
{
  namespace exceptions
  {
    class InvalidNodeError : public std::runtime_error
    {
    public:
      InvalidNodeError() : std::runtime_error("node is invalid") {}
    };

    // Any kind of name (node, namespace, topic, service) is invalid. The message has rclcpp's format.
    class NameValidationError : public std::invalid_argument
    {
    public:
      NameValidationError(const char *name_type_, const char *name_, const char *error_msg_, size_t invalid_index_)
          : std::invalid_argument(format_error(name_type_, name_, error_msg_, invalid_index_)),
            name_type(name_type_), name(name_), error_msg(error_msg_), invalid_index(invalid_index_)
      {
      }

      static std::string format_error(const char *name_type, const char *name, const char *error_msg,
                                      size_t invalid_index)
      {
        std::string msg;
        msg += "Invalid ";
        msg += name_type;
        msg += ": ";
        msg += error_msg;
        msg += ":\n  '";
        msg += name;
        msg += "'\n   ";
        msg += std::string(invalid_index, ' ');
        msg += "^\n";
        return msg;
      }

      const std::string name_type;
      const std::string name;
      const std::string error_msg;
      const size_t invalid_index;
    };

    class InvalidNodeNameError : public NameValidationError
    {
    public:
      InvalidNodeNameError(const char *node_name, const char *error_msg, size_t invalid_index)
          : NameValidationError("node name", node_name, error_msg, invalid_index)
      {
      }
    };

    class InvalidNamespaceError : public NameValidationError
    {
    public:
      InvalidNamespaceError(const char *namespace_, const char *error_msg, size_t invalid_index)
          : NameValidationError("namespace", namespace_, error_msg, invalid_index)
      {
      }
    };

    class InvalidTopicNameError : public NameValidationError
    {
    public:
      InvalidTopicNameError(const char *namespace_, const char *error_msg, size_t invalid_index)
          : NameValidationError("topic name", namespace_, error_msg, invalid_index)
      {
      }
    };

    class InvalidServiceNameError : public NameValidationError
    {
    public:
      InvalidServiceNameError(const char *namespace_, const char *error_msg, size_t invalid_index)
          : NameValidationError("service name", namespace_, error_msg, invalid_index)
      {
      }
    };

    class UnimplementedError : public std::runtime_error
    {
    public:
      UnimplementedError() : std::runtime_error("This code is unimplemented.") {}
      explicit UnimplementedError(const std::string &msg) : std::runtime_error(msg) {}
    };

    // rcl errors. LWRCL raises these where rclcpp would, with a return code (rcl_ret_t values, e.g. 1
    // RCL_RET_ERROR, 11 RCL_RET_INVALID_ARGUMENT) and a message instead of an rcl error state.
    class RCLErrorBase
    {
    public:
      RCLErrorBase(int ret_, const std::string &message_)
          : ret(ret_), message(message_), file(), line(0), formatted_message(message_)
      {
      }
      virtual ~RCLErrorBase() {}

      int ret;
      std::string message;
      std::string file;
      size_t line;
      std::string formatted_message;
    };

    class RCLError : public RCLErrorBase, public std::runtime_error
    {
    public:
      RCLError(int ret_, const std::string &message_, const std::string &prefix)
          : RCLErrorBase(ret_, message_), std::runtime_error(prefix.empty() ? message_ : prefix + ": " + message_)
      {
      }
      RCLError(const RCLErrorBase &base_exc, const std::string &prefix)
          : RCLErrorBase(base_exc),
            std::runtime_error(prefix.empty() ? base_exc.formatted_message : prefix + ": " + base_exc.formatted_message)
      {
      }
    };

    class RCLBadAlloc : public RCLErrorBase, public std::bad_alloc
    {
    public:
      RCLBadAlloc(int ret_, const std::string &message_) : RCLErrorBase(ret_, message_) {}
      explicit RCLBadAlloc(const RCLErrorBase &base_exc) : RCLErrorBase(base_exc) {}
    };

    class RCLInvalidArgument : public RCLErrorBase, public std::invalid_argument
    {
    public:
      RCLInvalidArgument(int ret_, const std::string &message_, const std::string &prefix)
          : RCLErrorBase(ret_, message_), std::invalid_argument(prefix.empty() ? message_ : prefix + ": " + message_)
      {
      }
      RCLInvalidArgument(const RCLErrorBase &base_exc, const std::string &prefix)
          : RCLErrorBase(base_exc),
            std::invalid_argument(prefix.empty() ? base_exc.formatted_message
                                                 : prefix + ": " + base_exc.formatted_message)
      {
      }
    };

    class RCLInvalidROSArgsError : public RCLErrorBase, public std::runtime_error
    {
    public:
      RCLInvalidROSArgsError(int ret_, const std::string &message_, const std::string &prefix)
          : RCLErrorBase(ret_, message_), std::runtime_error(prefix.empty() ? message_ : prefix + ": " + message_)
      {
      }
      RCLInvalidROSArgsError(const RCLErrorBase &base_exc, const std::string &prefix)
          : RCLErrorBase(base_exc),
            std::runtime_error(prefix.empty() ? base_exc.formatted_message : prefix + ": " + base_exc.formatted_message)
      {
      }
    };

    class UnknownROSArgsError : public std::runtime_error
    {
    public:
      explicit UnknownROSArgsError(std::vector<std::string> &&unknown_ros_args_in)
          : std::runtime_error("found unknown ROS arguments: '" + join(unknown_ros_args_in) + "'"),
            unknown_ros_args(std::move(unknown_ros_args_in))
      {
      }
      const std::vector<std::string> unknown_ros_args;

    private:
      static std::string join(const std::vector<std::string> &v)
      {
        std::string out;
        for (size_t i = 0; i < v.size(); ++i) out += (i ? "', '" : "") + v[i];
        return out;
      }
    };

    class UnknownTypeError : public std::runtime_error
    {
    public:
      explicit UnknownTypeError(const std::string &type) : std::runtime_error("Unknown type: " + type) {}
    };

    class InvalidEventError : public std::runtime_error
    {
    public:
      InvalidEventError() : std::runtime_error("event is invalid") {}
    };

    class EventNotRegisteredError : public std::runtime_error
    {
    public:
      EventNotRegisteredError() : std::runtime_error("event already registered") {}
    };

    class MissingGroupNodeException : public std::runtime_error
    {
    public:
      explicit MissingGroupNodeException(const std::string &obj_type)
          : std::runtime_error("cannot create: " + obj_type + " , callback group not in node")
      {
      }
    };

    class InvalidQosOverridesException : public std::runtime_error
    {
      using std::runtime_error::runtime_error;
    };

    class QoSCheckCompatibleException : public std::runtime_error
    {
      using std::runtime_error::runtime_error;
    };
  } // namespace exceptions
} // namespace lwrcl
