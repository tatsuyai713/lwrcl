#pragma once

// Declarations the Node class needs for its node-interface methods (core/node_interfaces_methods.inc).
// The definitions are in core/node_interfaces.hpp, included at the end of the backend's lwrcl.hpp.

#include <atomic>
#include <chrono>
#include <cstddef>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "core/callback_group.hpp"
#include "core/exceptions.hpp"
#include "core/names.hpp"

namespace rclcpp
{
  class Context;
}

namespace lwrcl
{
  namespace detail
  {
    // What a node takes from NodeOptions::context() (filled in when the option is set, see
    // core/node_options.inc and rclcpp/context.hpp): whether the context is one of the program's own
    // (not the default context), whether it was initialized, its domain id and the enclave its
    // init() arguments named ("--ros-args --enclave <name>"; empty: none). Plain data, so the
    // library needs no rclcpp::Context to read it.
    struct ContextGraph
    {
      bool own = false;
      bool valid = true;
      size_t domain_id = 0;
      std::string enclave;
    };
  } // namespace detail

  class TopicEndpointInfo;
  class Event;
  namespace node_interfaces
  {
    class NodeBaseInterface;
    class NodeClockInterface;
    class NodeGraphInterface;
    class NodeLoggingInterface;
    class NodeTimersInterface;
    class NodeTopicsInterface;
    class NodeServicesInterface;
    class NodeParametersInterface;
    class NodeTimeSourceInterface;
    class NodeWaitablesInterface;
    class NodeTypeDescriptionsInterface;
    namespace detail
    {
      struct NodeAccess;
    } // namespace detail
  } // namespace node_interfaces
} // namespace lwrcl
