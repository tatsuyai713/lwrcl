#pragma once

#include <memory>
#include <deque>
#define LWRCL_MIDDLEWARE_NODE 1

#include "core/context_graph.hpp"
#include "core/response_promise.hpp"
#include "core/parameter_types.hpp"

namespace rclcpp { class Context; }

namespace lwrcl
{
  class Node;
  namespace node_interfaces
  {
    // Middleware executors already take the owning Node directly.
    using NodeBaseInterface = Node;
  }

  class Executor
  {
  public:
    using SharedPtr = std::shared_ptr<Executor>;
    virtual ~Executor() = default;
    virtual void add_node(std::shared_ptr<Node>) = 0;
    virtual void remove_node(std::shared_ptr<Node>) = 0;
    virtual void spin() = 0;
    virtual void spin_some() = 0;
    virtual void cancel() = 0;
  };
} // namespace lwrcl

#include "core/node_interface_access.hpp"
