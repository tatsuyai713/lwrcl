#pragma once

// The rclcpp names around nodes that rclcpp.hpp provides through this header (Zenoh, Native):
// rclcpp::create_timer / create_wall_timer / create_publisher / create_subscription / create_service /
// create_client free functions, spin(base) / spin_some(base), rclcpp::TimeSource, GenericTimer,
// Event, TopicEndpointInfo, EndpointType, JumpHandler, expand_topic_or_service_name, the QoS names
// added for rclcpp (RosoutQoS, BestAvailableQoS, qos_check_compatible, ...). Header-only.

#include <chrono>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace rclcpp
{
  using Event = lwrcl::Event;
  using TopicEndpointInfo = lwrcl::TopicEndpointInfo;
  using EndpointType = lwrcl::EndpointType;
  using JumpHandler = lwrcl::JumpHandler;
  using RosoutQoS = lwrcl::RosoutQoS;
  using BestAvailableQoS = lwrcl::BestAvailableQoS;
  using QoSCompatibility = lwrcl::QoSCompatibility;
  using QoSCheckCompatibleResult = lwrcl::QoSCheckCompatibleResult;
  using lwrcl::qos_check_compatible;
  // rclcpp::GenericTimer<CallbackT>: LWRCL has one timer class.
  template <typename CallbackT>
  using GenericTimer = lwrcl::TimerBase;

  namespace detail
  {
    // The lwrcl::Node behind a node-like argument: a node (pointer, shared pointer, reference), a
    // class with get_node_base_interface() (e.g. a LifecycleNode), or a node interface.
    template <class NodeT>
    lwrcl::Node &node_core(NodeT &&node)
    {
      auto &n = lwrcl::node_interfaces::detail::deref(std::forward<NodeT>(node));
      using N = std::decay_t<decltype(n)>;
      if constexpr (std::is_base_of<lwrcl::node_interfaces::NodeInterfaceBase, N>::value) return n.lwrcl_node();
      else if constexpr (std::is_base_of<lwrcl::Node, N>::value) return n;
      else return n.get_node_base_interface()->lwrcl_node();
    }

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

  // rclcpp/create_publisher.hpp, create_subscription.hpp: node is a node or a NodeTopicsInterface.
  template <typename MessageT, typename NodeT, typename... Options>
  std::shared_ptr<rclcpp::Publisher<MessageT>> create_publisher(NodeT &&node, const std::string &topic_name,
                                                                const rclcpp::QoS &qos, Options &&...options)
  {
    return detail::node_core(std::forward<NodeT>(node))
        .template create_publisher<MessageT>(topic_name, qos, std::forward<Options>(options)...);
  }

  template <typename MessageT, typename NodeT, typename CallbackT, typename... Options>
  std::shared_ptr<rclcpp::Subscription<MessageT>> create_subscription(NodeT &&node, const std::string &topic_name,
                                                                      const rclcpp::QoS &qos, CallbackT &&callback,
                                                                      Options &&...options)
  {
    return detail::node_core(std::forward<NodeT>(node))
        .template create_subscription<MessageT>(topic_name, qos, std::forward<CallbackT>(callback),
                                                std::forward<Options>(options)...);
  }

  // rclcpp/create_service.hpp, create_client.hpp.
  template <typename ServiceT, typename CallbackT>
  auto create_service(std::shared_ptr<node_interfaces::NodeBaseInterface> node_base,
                      std::shared_ptr<node_interfaces::NodeServicesInterface> node_services,
                      const std::string &service_name, CallbackT &&callback, const rclcpp::QoS &qos,
                      rclcpp::CallbackGroup::SharedPtr group)
  {
    (void)node_base;
    return node_services->lwrcl_node().template create_service<ServiceT>(service_name, std::forward<CallbackT>(callback),
                                                                         qos, group);
  }

  template <typename ServiceT>
  auto create_client(std::shared_ptr<node_interfaces::NodeBaseInterface> node_base,
                     std::shared_ptr<node_interfaces::NodeGraphInterface> node_graph,
                     std::shared_ptr<node_interfaces::NodeServicesInterface> node_services,
                     const std::string &service_name, const rclcpp::QoS &qos = rclcpp::ServicesQoS(),
                     rclcpp::CallbackGroup::SharedPtr group = nullptr)
  {
    (void)node_base;
    (void)node_graph;
    return node_services->lwrcl_node().template create_client<ServiceT>(service_name, qos, group);
  }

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

  // rclcpp/expand_topic_or_service_name.hpp
  inline std::string expand_topic_or_service_name(const std::string &name, const std::string &node_name,
                                                  const std::string &namespace_, bool is_service = false)
  {
    lwrcl::core::validate_node_name(node_name);
    lwrcl::core::validate_namespace(namespace_);
    return lwrcl::core::expand_topic_name(name, node_name, namespace_, is_service);
  }

  // rclcpp::TimeSource. LWRCL nodes run their own time source (use_sim_time drives the node clock
  // from /clock on a thread of its own), so a TimeSource connects clocks to that of the attached
  // node: an attached clock shares the node clock's ROS time. Attach and detach clocks while no
  // other thread uses them (attaching replaces the clock's state).
  class TimeSource
  {
  public:
    using SharedPtr = std::shared_ptr<TimeSource>;

    explicit TimeSource(std::shared_ptr<rclcpp::Node> node, const rclcpp::QoS &qos = rclcpp::ClockQoS(),
                        bool use_clock_thread = true)
        : qos_(qos), use_clock_thread_(use_clock_thread)
    {
      attachNode(std::move(node));
    }
    explicit TimeSource(const rclcpp::QoS &qos = rclcpp::ClockQoS(), bool use_clock_thread = true)
        : qos_(qos), use_clock_thread_(use_clock_thread)
    {
    }
    TimeSource(const TimeSource &) = delete;
    TimeSource &operator=(const TimeSource &) = delete;
    ~TimeSource() { detachNode(); }

    void attachNode(rclcpp::Node::SharedPtr node)
    {
      if (!node) throw std::invalid_argument("node is null");
      node_clock_ = node->get_clock();
      for (auto &c : clocks_) *c = *node_clock_;
    }
    template <class Base, class... Rest>
    void attachNode(std::shared_ptr<Base> node_base, Rest &&...)
    {
      attachNode(node_base->lwrcl_shared_node());
    }
    void detachNode()
    {
      for (auto &c : clocks_) *c = rclcpp::Clock(RCL_ROS_TIME);
      node_clock_.reset();
    }
    void attachClock(rclcpp::Clock::SharedPtr clock)
    {
      if (!clock) throw std::invalid_argument("clock is null");
      if (clock->get_clock_type() != RCL_ROS_TIME)
        throw std::invalid_argument("Cannot attach clock to a time source that's not a ROS clock");
      if (node_clock_ && clock != node_clock_) *clock = *node_clock_;
      clocks_.push_back(std::move(clock));
    }
    void detachClock(rclcpp::Clock::SharedPtr clock)
    {
      for (auto it = clocks_.begin(); it != clocks_.end(); ++it)
      {
        if (*it != clock) continue;
        if (clock != node_clock_) *clock = rclcpp::Clock(RCL_ROS_TIME);
        clocks_.erase(it);
        return;
      }
    }
    bool get_use_clock_thread() { return use_clock_thread_; }
    void set_use_clock_thread(bool use_clock_thread) { use_clock_thread_ = use_clock_thread; }
    bool clock_thread_is_joinable() { return false; }

  private:
    rclcpp::QoS qos_;
    bool use_clock_thread_;
    rclcpp::Clock::SharedPtr node_clock_;
    std::vector<rclcpp::Clock::SharedPtr> clocks_;
  };
} // namespace rclcpp
