#pragma once

#include "rclcpp/detail/node_core.hpp"

#ifdef LWRCL_CORE_NODE_INTERFACES_HPP_
namespace rclcpp
{
  namespace detail
  {
    template <typename DurationRepT, typename DurationT>
    std::chrono::nanoseconds safe_cast_to_period_in_ns(std::chrono::duration<DurationRepT, DurationT> period)
    {
      if (period < std::chrono::duration<DurationRepT, DurationT>::zero())
        throw std::invalid_argument{"timer period cannot be negative"};
      constexpr auto maximum_safe_cast_ns = std::chrono::nanoseconds::max() - std::chrono::duration<DurationRepT, DurationT>(1);
      constexpr auto ns_max_as_double =
          std::chrono::duration_cast<std::chrono::duration<double, std::chrono::nanoseconds::period>>(maximum_safe_cast_ns);
      if (period > ns_max_as_double)
        throw std::invalid_argument{"timer period must be less than std::chrono::nanoseconds::max()"};
      return std::chrono::duration_cast<std::chrono::nanoseconds>(period);
    }

    template <class CallbackT>
    std::shared_ptr<lwrcl::TimerBase> make_timer(lwrcl::Node &node, const lwrcl::Clock &clock,
                                                 std::chrono::nanoseconds period, CallbackT &&callback, bool autostart)
    {
      using Callback = std::decay_t<CallbackT>;
      auto holder = std::make_shared<std::weak_ptr<lwrcl::TimerBase>>();
      std::function<void()> fn;
      if constexpr (std::is_invocable_v<Callback &>)
      {
        fn = [cb = Callback(std::forward<CallbackT>(callback))]() mutable { cb(); };
      }
      else
      {
        static_assert(std::is_invocable_v<Callback &, lwrcl::TimerBase &>,
                      "Timer callbacks take no argument or a TimerBase &");
        fn = [cb = Callback(std::forward<CallbackT>(callback)), holder]() mutable {
          if (auto t = holder->lock()) cb(*t);
        };
      }
      auto timer = std::make_shared<lwrcl::TimerBase>(lwrcl::Duration(period), std::move(fn),
                                                      node.lwrcl_callback_mutex(), clock);
      *holder = timer;
      if (!autostart) timer->cancel();
      return timer;
    }
  } // namespace detail

  // rclcpp/create_timer.hpp
  template <typename DurationRepT, typename DurationT, typename CallbackT>
  typename rclcpp::GenericTimer<CallbackT>::SharedPtr create_timer(
      rclcpp::Clock::SharedPtr clock, std::chrono::duration<DurationRepT, DurationT> period, CallbackT callback,
      rclcpp::CallbackGroup::SharedPtr group, node_interfaces::NodeBaseInterface *node_base,
      node_interfaces::NodeTimersInterface *node_timers, bool autostart = true)
  {
    if (clock == nullptr) throw std::invalid_argument{"clock cannot be null"};
    if (node_base == nullptr) throw std::invalid_argument{"input node_base cannot be null"};
    if (node_timers == nullptr) throw std::invalid_argument{"input node_timers cannot be null"};
    auto timer = detail::make_timer(node_base->lwrcl_node(), *clock, detail::safe_cast_to_period_in_ns(period),
                                    std::move(callback), autostart);
    node_timers->add_timer(timer, group);
    return timer;
  }

  template <typename CallbackT>
  typename rclcpp::TimerBase::SharedPtr create_timer(
      std::shared_ptr<node_interfaces::NodeBaseInterface> node_base,
      std::shared_ptr<node_interfaces::NodeTimersInterface> node_timers, rclcpp::Clock::SharedPtr clock,
      rclcpp::Duration period, CallbackT &&callback, rclcpp::CallbackGroup::SharedPtr group = nullptr,
      bool autostart = true)
  {
    return create_timer(clock, period.to_chrono<std::chrono::nanoseconds>(), std::forward<CallbackT>(callback), group,
                        node_base.get(), node_timers.get(), autostart);
  }

  template <typename NodeT, typename CallbackT,
            typename = std::enable_if_t<!std::is_convertible<NodeT, rclcpp::Clock::SharedPtr>::value>>
  typename rclcpp::TimerBase::SharedPtr create_timer(NodeT node, rclcpp::Clock::SharedPtr clock,
                                                     rclcpp::Duration period, CallbackT &&callback,
                                                     rclcpp::CallbackGroup::SharedPtr group = nullptr,
                                                     bool autostart = true)
  {
    auto &core = detail::node_core(node);
    return create_timer(clock, period.to_chrono<std::chrono::nanoseconds>(), std::forward<CallbackT>(callback), group,
                        core.get_node_base_interface().get(), core.get_node_timers_interface().get(), autostart);
  }

  template <typename DurationRepT, typename DurationT, typename CallbackT>
  typename rclcpp::WallTimer<CallbackT>::SharedPtr create_wall_timer(
      std::chrono::duration<DurationRepT, DurationT> period, CallbackT callback, rclcpp::CallbackGroup::SharedPtr group,
      node_interfaces::NodeBaseInterface *node_base, node_interfaces::NodeTimersInterface *node_timers,
      bool autostart = true)
  {
    if (node_base == nullptr) throw std::invalid_argument{"input node_base cannot be null"};
    if (node_timers == nullptr) throw std::invalid_argument{"input node_timers cannot be null"};
    auto timer = detail::make_timer(node_base->lwrcl_node(), lwrcl::Clock(RCL_STEADY_TIME),
                                    detail::safe_cast_to_period_in_ns(period), std::move(callback), autostart);
    node_timers->add_timer(timer, group);
    return timer;
  }
} // namespace rclcpp
#endif
