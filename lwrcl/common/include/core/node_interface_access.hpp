#pragma once

#include <memory>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include "core/node_interface_types.hpp"

// NodeBaseInterface is a Node alias on middleware backends and a class on Native and Zenoh.
namespace lwrcl
{
  namespace node_interfaces
  {
    // ---- get_node_*_interface(node): a node (pointer, shared pointer, reference) or the interface ----
    namespace detail
    {
      template <class T>
      struct is_shared_ptr : std::false_type
      {
      };
      template <class T>
      struct is_shared_ptr<std::shared_ptr<T>> : std::true_type
      {
      };
      template <class T>
      decltype(auto) deref(T &&node)
      {
        using D = std::decay_t<T>;
        if constexpr (is_shared_ptr<D>::value || std::is_pointer<D>::value)
        {
          if (!node) throw std::invalid_argument("node is null");
          return (*node);
        }
        else
        {
          return (node);
        }
      }
    } // namespace detail

#define LWRCL_GET_NODE_INTERFACE(Name, method)                                                       \
  inline std::shared_ptr<Name> method(const std::shared_ptr<Name> &iface) { return iface; }         \
  inline std::shared_ptr<Name> method(Name *iface)                                                  \
  {                                                                                                  \
    return std::shared_ptr<Name>(std::shared_ptr<Name>(), iface);                                   \
  }                                                                                                  \
  template <class NodeT, class = std::enable_if_t<!std::is_convertible<NodeT, std::shared_ptr<Name>>::value && \
                                                  !std::is_convertible<NodeT, Name *>::value>>        \
  auto method(NodeT &&node)->decltype(detail::deref(std::forward<NodeT>(node)).method())             \
  {                                                                                                  \
    return detail::deref(std::forward<NodeT>(node)).method();                                       \
  }
    LWRCL_GET_NODE_INTERFACE(NodeBaseInterface, get_node_base_interface)
    LWRCL_GET_NODE_INTERFACE(NodeClockInterface, get_node_clock_interface)
    LWRCL_GET_NODE_INTERFACE(NodeGraphInterface, get_node_graph_interface)
    LWRCL_GET_NODE_INTERFACE(NodeLoggingInterface, get_node_logging_interface)
    LWRCL_GET_NODE_INTERFACE(NodeTimersInterface, get_node_timers_interface)
    LWRCL_GET_NODE_INTERFACE(NodeTopicsInterface, get_node_topics_interface)
    LWRCL_GET_NODE_INTERFACE(NodeServicesInterface, get_node_services_interface)
    LWRCL_GET_NODE_INTERFACE(NodeParametersInterface, get_node_parameters_interface)
    LWRCL_GET_NODE_INTERFACE(NodeTimeSourceInterface, get_node_time_source_interface)
    LWRCL_GET_NODE_INTERFACE(NodeWaitablesInterface, get_node_waitables_interface)
    LWRCL_GET_NODE_INTERFACE(NodeTypeDescriptionsInterface, get_node_type_descriptions_interface)
#undef LWRCL_GET_NODE_INTERFACE
  } // namespace node_interfaces
} // namespace lwrcl
