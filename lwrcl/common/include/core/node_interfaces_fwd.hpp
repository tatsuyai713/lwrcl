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
#include "core/context_graph.hpp"
#include "core/exceptions.hpp"
#include "core/names.hpp"

namespace rclcpp
{
  class Context;
}

namespace lwrcl
{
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
