#pragma once

#include "rclcpp/node.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"

namespace rclcpp
{
  inline void spin(std::shared_ptr<Node> node)
  {
    lwrcl::spin(node);
  }
  inline void spin_some(std::shared_ptr<Node> node)
  {
    lwrcl::spin_some(node);
  }
} // namespace rclcpp

#ifndef LWRCL_ZENOH_PICO
#include "rclcpp/executors/multi_threaded_executor.hpp"

namespace rclcpp
{
  using Executor = lwrcl::Executor;
  using ExecutorOptions = lwrcl::ExecutorOptions;
  template <typename DurationT = std::chrono::nanoseconds>
  inline FutureReturnCode spin_until_future_complete(
      std::shared_ptr<Node> node,
      std::shared_ptr<FutureBase> future,
      const DurationT &timeout = std::chrono::nanoseconds(-1))
  {
    return lwrcl::spin_until_future_complete(node, future, timeout);
  }
  template <typename FutureT, typename DurationT = std::chrono::nanoseconds,
            typename = decltype(std::declval<const FutureT &>().wait_for(std::chrono::seconds(0)))>
  inline FutureReturnCode spin_until_future_complete(
      std::shared_ptr<Node> node,
      const FutureT &future,
      const DurationT &timeout = std::chrono::nanoseconds(-1))
  {
    return lwrcl::spin_until_future_complete(node, future, timeout);
  }
#ifdef LWRCL_HAS_EXECUTOR_BASE
  namespace experimental
  {
    namespace executors
    {
      using EventsExecutor = lwrcl::experimental::executors::EventsExecutor;
      using EventsQueue = lwrcl::experimental::executors::EventsQueue;
      using SimpleEventsQueue = lwrcl::experimental::executors::SimpleEventsQueue;
    } // namespace executors
  } // namespace experimental
  // rclcpp::spin_until_future_complete(node, ...) for nodes derived from rclcpp::Node.
  template <typename NodeT, typename FutureT, typename DurationT = std::chrono::nanoseconds,
            typename = std::enable_if_t<std::is_base_of<Node, NodeT>::value && !std::is_same<Node, NodeT>::value>>
  inline FutureReturnCode spin_until_future_complete(
      std::shared_ptr<NodeT> node, const FutureT &future, const DurationT &timeout = std::chrono::nanoseconds(-1))
  {
    return ::lwrcl::spin_until_future_complete(std::static_pointer_cast<Node>(node), future, timeout);
  }
  namespace executors
  {
    // rclcpp::executors::spin_node_until_future_complete / spin_node_once / spin_node_some.
    template <typename FutureT, typename DurationT = std::chrono::nanoseconds>
    inline FutureReturnCode spin_node_until_future_complete(
        lwrcl::Executor &executor, std::shared_ptr<Node> node, const FutureT &future,
        const DurationT &timeout = std::chrono::nanoseconds(-1))
    {
      executor.add_node(node);
      FutureReturnCode result;
      try
      {
        result = executor.spin_until_future_complete(future, timeout);
      }
      catch (...)
      {
        try { executor.remove_node(node); } catch (...) {}
        throw;
      }
      executor.remove_node(node);
      return result;
    }
  } // namespace executors
#endif
#ifdef LWRCL_CORE_NODE_INTERFACES_HPP_
  // rclcpp::spin(node->get_node_base_interface()) and spin_some(base).
  inline void spin(std::shared_ptr<node_interfaces::NodeBaseInterface> node_base)
  {
    if (!node_base) throw std::invalid_argument("node_base is null");
    lwrcl::spin(node_base->lwrcl_shared_node());
  }
  inline void spin_some(std::shared_ptr<node_interfaces::NodeBaseInterface> node_base)
  {
    if (!node_base) throw std::invalid_argument("node_base is null");
    lwrcl::spin_some(node_base->lwrcl_shared_node());
  }
#endif
} // namespace rclcpp
#endif
