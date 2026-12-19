// rclcpp_lifecycle::LifecycleNode (ROS 2 Jazzy API). Header-only: works with a prebuilt LWRCL library.
//
// As rclcpp_lifecycle, the node runs the ROS 2 lifecycle state machine (rcl_lifecycle's default one:
// the same states, transitions, labels and ids), calls on_configure/on_activate/... (or the callbacks
// given to register_on_*), activates and deactivates its LifecyclePublishers in the default
// on_activate()/on_deactivate(), and, unless enable_communication_interface is false, serves
//   <node>/change_state, <node>/get_state, <node>/get_available_states,
//   <node>/get_available_transitions, <node>/get_transition_graph   (lifecycle_msgs services)
// and publishes lifecycle_msgs/msg/TransitionEvent on <node>/transition_event, so `ros2 lifecycle`
// drives it. As rcl_lifecycle, an event carries only start_state and goal_state (timestamp 0, empty
// transition). Applications link the lifecycle_msgs message library.
//
// As rclcpp, LifecycleNode is not an rclcpp::Node: spin it through its base interface,
//   rclcpp::spin(node->get_node_base_interface());   executor.add_node(node->get_node_base_interface());
// Its topics, services, timers and parameters belong to an rclcpp::Node of the same name and
// namespace that it keeps inside.
#ifndef RCLCPP_LIFECYCLE__LIFECYCLE_NODE_HPP_
#define RCLCPP_LIFECYCLE__LIFECYCLE_NODE_HPP_

#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "rclcpp/node.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/executors.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "lifecycle_msgs/msg/transition_description.hpp"
#include "lifecycle_msgs/msg/transition_event.hpp"
#include "lifecycle_msgs/srv/change_state.hpp"
#include "lifecycle_msgs/srv/get_available_states.hpp"
#include "lifecycle_msgs/srv/get_available_transitions.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "rclcpp_lifecycle/managed_entity.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "rclcpp_lifecycle/transition.hpp"
#include "rclcpp_lifecycle/visibility_control.h"

#ifdef LWRCL_ZENOH_PICO
#error "rclcpp_lifecycle is not available with the zenoh-pico backend (it has no rclcpp::NodeOptions)"
#endif

#if defined(_WIN32)
#pragma push_macro("ERROR")
#undef ERROR
#endif

namespace rclcpp_lifecycle
{
template <typename AllocatorT>
using PublisherOptionsWithAllocator = rclcpp::PublisherOptionsWithAllocator<AllocatorT>;
template <typename AllocatorT>
using SubscriptionOptionsWithAllocator = rclcpp::SubscriptionOptionsWithAllocator<AllocatorT>;

template <typename AllocatorT>
PublisherOptionsWithAllocator<AllocatorT> create_default_publisher_options()
{
  return rclcpp::PublisherOptionsWithAllocator<AllocatorT>();
}

template <typename AllocatorT>
SubscriptionOptionsWithAllocator<AllocatorT> create_default_subscription_options()
{
  return rclcpp::SubscriptionOptionsWithAllocator<AllocatorT>();
}

namespace detail
{
// rcl_lifecycle's default state machine.
struct StateDesc
{
  uint8_t id;
  const char *label;
};
struct TransitionDesc
{
  uint8_t id;
  const char *label;
  uint8_t start;
  uint8_t goal;
};
inline const std::vector<StateDesc> &lifecycle_states()
{
  static const std::vector<StateDesc> states = {
      {0, "unknown"},      {1, "unconfigured"}, {2, "inactive"},     {3, "active"},
      {4, "finalized"},    {10, "configuring"}, {11, "cleaningup"},  {12, "shuttingdown"},
      {13, "activating"},  {14, "deactivating"}, {15, "errorprocessing"}};
  return states;
}
inline const std::vector<TransitionDesc> &lifecycle_transitions()
{
  static const std::vector<TransitionDesc> transitions = {
      {1, "configure", 1, 10},           {10, "transition_success", 10, 2}, {11, "transition_failure", 10, 1},
      {12, "transition_error", 10, 15},  {2, "cleanup", 2, 11},             {20, "transition_success", 11, 1},
      {21, "transition_failure", 11, 2}, {22, "transition_error", 11, 15},  {3, "activate", 2, 13},
      {30, "transition_success", 13, 3}, {31, "transition_failure", 13, 2}, {32, "transition_error", 13, 15},
      {4, "deactivate", 3, 14},          {40, "transition_success", 14, 2}, {41, "transition_failure", 14, 3},
      {42, "transition_error", 14, 15},  {5, "shutdown", 1, 12},            {6, "shutdown", 2, 12},
      {7, "shutdown", 3, 12},            {50, "transition_success", 12, 4}, {51, "transition_failure", 12, 4},
      {52, "transition_error", 12, 15},  {60, "transition_success", 15, 1}, {61, "transition_failure", 15, 4},
      {62, "transition_error", 15, 4}};
  return transitions;
}
inline const char *lifecycle_state_label(uint8_t id)
{
  for (const auto &s : lifecycle_states())
  {
    if (s.id == id) return s.label;
  }
  return "unknown";
}
inline State lifecycle_state(uint8_t id) { return State(id, lifecycle_state_label(id)); }
inline Transition lifecycle_transition(const TransitionDesc &t)
{
  return Transition(t.id, t.label, lifecycle_state(t.start), lifecycle_state(t.goal));
}

template <class N, class = void>
struct has_node_base_interface : std::false_type
{
};
template <class N>
struct has_node_base_interface<N, std::void_t<decltype(std::declval<N &>().get_node_base_interface())>>
    : std::true_type
{
};

// A parameter of the forwarding templates that is not given.
struct NoType
{
};
} // namespace detail

class LifecycleNode : public node_interfaces::LifecycleNodeInterface,
                      public std::enable_shared_from_this<LifecycleNode>
{
public:
  RCLCPP_SMART_PTR_DEFINITIONS(LifecycleNode)

  explicit LifecycleNode(const std::string &node_name, const rclcpp::NodeOptions &options = rclcpp::NodeOptions(),
                         bool enable_communication_interface = true)
      : LifecycleNode(node_name, "", options, enable_communication_interface)
  {
  }

  LifecycleNode(const std::string &node_name, const std::string &namespace_,
                const rclcpp::NodeOptions &options = rclcpp::NodeOptions(),
                bool enable_communication_interface = true)
      : node_(std::make_shared<rclcpp::Node>(node_name, namespace_, options)), impl_(std::make_shared<Impl>())
  {
    impl_->owner = this;
    impl_->logger = node_->get_logger();
    // The default callbacks are the virtual on_* functions (as rclcpp: register_on_* replaces them).
    impl_->callbacks[10] = [this](const State &s) { return on_configure(s); };
    impl_->callbacks[11] = [this](const State &s) { return on_cleanup(s); };
    impl_->callbacks[12] = [this](const State &s) { return on_shutdown(s); };
    impl_->callbacks[13] = [this](const State &s) { return on_activate(s); };
    impl_->callbacks[14] = [this](const State &s) { return on_deactivate(s); };
    impl_->callbacks[15] = [this](const State &s) { return on_error(s); };
    if (enable_communication_interface) init_communication_interface();
    // As rcl_lifecycle: the node starts unconfigured (the "create" transition is not published).
    impl_->current_state = detail::lifecycle_state(1);
  }

  virtual ~LifecycleNode()
  {
    // Requests that still reach the services (the inner node may outlive this object, e.g. in an
    // executor) find no node any more.
    std::lock_guard<std::recursive_mutex> lock(impl_->mutex);
    impl_->owner = nullptr;
    impl_->callbacks.clear();
  }

  LifecycleNode(const LifecycleNode &) = delete;
  LifecycleNode &operator=(const LifecycleNode &) = delete;

  const char *get_name() const { return node_->get_name(); }
  const char *get_namespace() const { return node_->get_namespace(); }
  const char *get_fully_qualified_name() const { return node_->get_fully_qualified_name(); }
  rclcpp::Logger get_logger() const { return node_->get_logger(); }

  rclcpp::CallbackGroup::SharedPtr create_callback_group(rclcpp::CallbackGroupType group_type,
                                                         bool automatically_add_to_executor_with_node = true)
  {
    return node_->create_callback_group(group_type, automatically_add_to_executor_with_node);
  }

  template <typename FunctionT, typename N = rclcpp::Node>
  void for_each_callback_group(const FunctionT &func)
  {
    static_cast<N &>(*node_).for_each_callback_group(func);
  }

  // A LifecyclePublisher, managed by this node (activated in on_activate(), deactivated in on_deactivate()).
  template <typename MessageT, typename AllocatorT = std::allocator<void>, typename QoST, typename... Args>
  std::shared_ptr<LifecyclePublisher<MessageT, AllocatorT>> create_publisher(const std::string &topic_name,
                                                                             const QoST &qos, Args &&...options)
  {
    auto publisher = std::make_shared<LifecyclePublisher<MessageT, AllocatorT>>(
        node_->template create_publisher<MessageT>(topic_name, qos, std::forward<Args>(options)...));
    add_managed_entity(publisher);
    return publisher;
  }

  template <typename MessageT, typename CallbackT, typename QoST, typename... Args>
  auto create_subscription(const std::string &topic_name, const QoST &qos, CallbackT &&callback, Args &&...args)
  {
    return node_->template create_subscription<MessageT>(topic_name, qos, std::forward<CallbackT>(callback),
                                                         std::forward<Args>(args)...);
  }

  template <typename DurationRepT, typename DurationT, typename CallbackT, typename... Args>
  auto create_wall_timer(std::chrono::duration<DurationRepT, DurationT> period, CallbackT callback, Args &&...args)
  {
    return node_->create_wall_timer(period, std::move(callback), std::forward<Args>(args)...);
  }

  template <typename DurationRepT, typename DurationT, typename CallbackT, typename... Args>
  auto create_timer(std::chrono::duration<DurationRepT, DurationT> period, CallbackT callback, Args &&...args)
  {
    return node_->create_timer(period, std::move(callback), std::forward<Args>(args)...);
  }

  template <typename ServiceT, typename... Args>
  auto create_client(const std::string &service_name, Args &&...args)
  {
    return node_->template create_client<ServiceT>(service_name, std::forward<Args>(args)...);
  }

  template <typename ServiceT, typename CallbackT, typename... Args>
  auto create_service(const std::string &service_name, CallbackT &&callback, Args &&...args)
  {
    return node_->template create_service<ServiceT>(service_name, std::forward<CallbackT>(callback),
                                                    std::forward<Args>(args)...);
  }

  template <typename AllocatorT = std::allocator<void>, typename... Args>
  auto create_generic_publisher(Args &&...args)
  {
    return inner<AllocatorT>().create_generic_publisher(std::forward<Args>(args)...);
  }

  template <typename AllocatorT = std::allocator<void>, typename... Args>
  auto create_generic_subscription(Args &&...args)
  {
    return inner<AllocatorT>().create_generic_subscription(std::forward<Args>(args)...);
  }

  // Parameters: the API of rclcpp::Node.
  template <typename ParameterT = detail::NoType, typename... Args>
  decltype(auto) declare_parameter(const std::string &name, Args &&...args)
  {
    if constexpr (std::is_same<ParameterT, detail::NoType>::value)
      return node_->declare_parameter(name, std::forward<Args>(args)...);
    else
      return node_->template declare_parameter<ParameterT>(name, std::forward<Args>(args)...);
  }
  template <typename ParameterT, typename... Args>
  auto declare_parameters(const std::string &namespace_, const std::map<std::string, ParameterT> &parameters,
                          Args &&...args)
  {
    return node_->declare_parameters(namespace_, parameters, std::forward<Args>(args)...);
  }
  template <typename ParameterT, typename... Args>
  auto declare_parameters(
      const std::string &namespace_,
      const std::map<std::string, std::pair<ParameterT, rcl_interfaces::msg::ParameterDescriptor>> &parameters,
      Args &&...args)
  {
    return node_->declare_parameters(namespace_, parameters, std::forward<Args>(args)...);
  }
  template <typename N = rclcpp::Node>
  void undeclare_parameter(const std::string &name)
  {
    static_cast<N &>(*node_).undeclare_parameter(name);
  }
  template <typename N = rclcpp::Node>
  bool has_parameter(const std::string &name) const
  {
    return static_cast<const N &>(*node_).has_parameter(name);
  }
  template <typename N = rclcpp::Node>
  auto set_parameter(const rclcpp::Parameter &parameter)
  {
    return static_cast<N &>(*node_).set_parameter(parameter);
  }
  template <typename N = rclcpp::Node>
  auto set_parameters(const std::vector<rclcpp::Parameter> &parameters)
  {
    return static_cast<N &>(*node_).set_parameters(parameters);
  }
  template <typename N = rclcpp::Node>
  auto set_parameters_atomically(const std::vector<rclcpp::Parameter> &parameters)
  {
    return static_cast<N &>(*node_).set_parameters_atomically(parameters);
  }
  template <typename N = rclcpp::Node>
  rclcpp::Parameter get_parameter(const std::string &name) const
  {
    return static_cast<const N &>(*node_).get_parameter(name);
  }
  template <typename ParameterT>
  bool get_parameter(const std::string &name, ParameterT &parameter) const
  {
    return node_->get_parameter(name, parameter);
  }
  template <typename ParameterT>
  bool get_parameter_or(const std::string &name, ParameterT &value, const ParameterT &alternative_value) const
  {
    return node_->get_parameter_or(name, value, alternative_value);
  }
  template <typename ParameterT>
  ParameterT get_parameter_or(const std::string &name, const ParameterT &alternative_value) const
  {
    return node_->get_parameter_or(name, alternative_value);
  }
  template <typename N = rclcpp::Node>
  std::vector<rclcpp::Parameter> get_parameters(const std::vector<std::string> &names) const
  {
    return static_cast<const N &>(*node_).get_parameters(names);
  }
  template <typename MapValueT>
  bool get_parameters(const std::string &prefix, std::map<std::string, MapValueT> &values) const
  {
    return node_->get_parameters(prefix, values);
  }
  template <typename N = rclcpp::Node>
  auto describe_parameter(const std::string &name) const
  {
    return static_cast<const N &>(*node_).describe_parameter(name);
  }
  template <typename N = rclcpp::Node>
  auto describe_parameters(const std::vector<std::string> &names) const
  {
    return static_cast<const N &>(*node_).describe_parameters(names);
  }
  template <typename N = rclcpp::Node>
  auto get_parameter_types(const std::vector<std::string> &names) const
  {
    return static_cast<const N &>(*node_).get_parameter_types(names);
  }
  template <typename N = rclcpp::Node>
  auto list_parameters(const std::vector<std::string> &prefixes, uint64_t depth) const
  {
    return static_cast<const N &>(*node_).list_parameters(prefixes, depth);
  }
  template <typename CallbackT>
  auto add_pre_set_parameters_callback(CallbackT callback)
  {
    return node_->add_pre_set_parameters_callback(std::move(callback));
  }
  template <typename CallbackT>
  auto add_on_set_parameters_callback(CallbackT callback)
  {
    return node_->add_on_set_parameters_callback(std::move(callback));
  }
  template <typename CallbackT>
  auto add_post_set_parameters_callback(CallbackT callback)
  {
    return node_->add_post_set_parameters_callback(std::move(callback));
  }
  template <typename HandleT>
  void remove_pre_set_parameters_callback(const HandleT *const handler)
  {
    node_->remove_pre_set_parameters_callback(handler);
  }
  template <typename HandleT>
  void remove_on_set_parameters_callback(const HandleT *const handler)
  {
    node_->remove_on_set_parameters_callback(handler);
  }
  template <typename HandleT>
  void remove_post_set_parameters_callback(const HandleT *const handler)
  {
    node_->remove_post_set_parameters_callback(handler);
  }

  // Graph: the API of rclcpp::Node.
  template <typename N = rclcpp::Node>
  std::vector<std::string> get_node_names() const
  {
    return static_cast<const N &>(*node_).get_node_names();
  }
  template <typename N = rclcpp::Node, typename... Args>
  auto get_topic_names_and_types(Args &&...args) const
  {
    return static_cast<const N &>(*node_).get_topic_names_and_types(std::forward<Args>(args)...);
  }
  template <typename N = rclcpp::Node>
  auto get_service_names_and_types() const
  {
    return static_cast<const N &>(*node_).get_service_names_and_types();
  }
  template <typename N = rclcpp::Node>
  auto get_service_names_and_types_by_node(const std::string &node_name, const std::string &namespace_) const
  {
    return static_cast<const N &>(*node_).get_service_names_and_types_by_node(node_name, namespace_);
  }
  template <typename N = rclcpp::Node>
  size_t count_publishers(const std::string &topic_name) const
  {
    return static_cast<const N &>(*node_).count_publishers(topic_name);
  }
  template <typename N = rclcpp::Node>
  size_t count_subscribers(const std::string &topic_name) const
  {
    return static_cast<const N &>(*node_).count_subscribers(topic_name);
  }
  template <typename N = rclcpp::Node>
  size_t count_clients(const std::string &service_name) const
  {
    return static_cast<const N &>(*node_).count_clients(service_name);
  }
  template <typename N = rclcpp::Node>
  size_t count_services(const std::string &service_name) const
  {
    return static_cast<const N &>(*node_).count_services(service_name);
  }
  template <typename N = rclcpp::Node, typename... Args>
  auto get_publishers_info_by_topic(const std::string &topic_name, Args &&...args) const
  {
    return static_cast<const N &>(*node_).get_publishers_info_by_topic(topic_name, std::forward<Args>(args)...);
  }
  template <typename N = rclcpp::Node, typename... Args>
  auto get_subscriptions_info_by_topic(const std::string &topic_name, Args &&...args) const
  {
    return static_cast<const N &>(*node_).get_subscriptions_info_by_topic(topic_name, std::forward<Args>(args)...);
  }
  template <typename N = rclcpp::Node>
  auto get_graph_event()
  {
    return static_cast<N &>(*node_).get_graph_event();
  }
  template <typename EventT, typename N = rclcpp::Node>
  void wait_for_graph_change(EventT event, std::chrono::nanoseconds timeout)
  {
    static_cast<N &>(*node_).wait_for_graph_change(std::move(event), timeout);
  }

  rclcpp::Clock::SharedPtr get_clock() { return node_->get_clock(); }
  std::shared_ptr<const rclcpp::Clock> get_clock() const { return node_->get_clock(); }
  rclcpp::Time now() const { return node_->now(); }
  const rclcpp::NodeOptions &get_node_options() const { return node_->get_node_options(); }

  // Node interfaces: those of the inner node. rclcpp::spin(node->get_node_base_interface()) and
  // executor.add_node(node->get_node_base_interface()) spin this node.
  template <typename N = rclcpp::Node, std::enable_if_t<detail::has_node_base_interface<N>::value, int> = 0>
  auto get_node_base_interface()
  {
    return static_cast<N &>(*node_).get_node_base_interface();
  }
  // Until the LWRCL in use has rclcpp::node_interfaces::NodeBaseInterface: the inner node, which
  // rclcpp::spin(), spin_some() and the executors accept.
  template <typename N = rclcpp::Node, std::enable_if_t<!detail::has_node_base_interface<N>::value, int> = 0>
  std::shared_ptr<N> get_node_base_interface()
  {
    return node_;
  }
#define LWRCL_LIFECYCLE_NODE_INTERFACE_GETTER(getter)                                              \
  template <typename N = rclcpp::Node>                                                             \
  auto getter()->decltype(std::declval<N &>().getter())                                            \
  {                                                                                                \
    return static_cast<N &>(*node_).getter();                                                      \
  }
  LWRCL_LIFECYCLE_NODE_INTERFACE_GETTER(get_node_clock_interface)
  LWRCL_LIFECYCLE_NODE_INTERFACE_GETTER(get_node_graph_interface)
  LWRCL_LIFECYCLE_NODE_INTERFACE_GETTER(get_node_logging_interface)
  LWRCL_LIFECYCLE_NODE_INTERFACE_GETTER(get_node_timers_interface)
  LWRCL_LIFECYCLE_NODE_INTERFACE_GETTER(get_node_topics_interface)
  LWRCL_LIFECYCLE_NODE_INTERFACE_GETTER(get_node_services_interface)
  LWRCL_LIFECYCLE_NODE_INTERFACE_GETTER(get_node_parameters_interface)
  LWRCL_LIFECYCLE_NODE_INTERFACE_GETTER(get_node_time_source_interface)
  LWRCL_LIFECYCLE_NODE_INTERFACE_GETTER(get_node_type_descriptions_interface)
  LWRCL_LIFECYCLE_NODE_INTERFACE_GETTER(get_node_waitables_interface)
#undef LWRCL_LIFECYCLE_NODE_INTERFACE_GETTER

  // State machine.
  const State &get_current_state() const
  {
    std::lock_guard<std::recursive_mutex> lock(impl_->mutex);
    return impl_->current_state;
  }

  std::vector<State> get_available_states() const
  {
    std::vector<State> states;
    for (const auto &s : detail::lifecycle_states()) states.emplace_back(s.id, s.label);
    return states;
  }

  std::vector<Transition> get_available_transitions() const
  {
    std::lock_guard<std::recursive_mutex> lock(impl_->mutex);
    std::vector<Transition> transitions;
    for (const auto &t : detail::lifecycle_transitions())
    {
      if (t.start == impl_->current_state.id()) transitions.push_back(detail::lifecycle_transition(t));
    }
    return transitions;
  }

  std::vector<Transition> get_transition_graph() const
  {
    std::vector<Transition> transitions;
    for (const auto &t : detail::lifecycle_transitions()) transitions.push_back(detail::lifecycle_transition(t));
    return transitions;
  }

  const State &trigger_transition(const Transition &transition) { return trigger_transition(transition.id()); }
  const State &trigger_transition(const Transition &transition, LifecycleNodeInterface::CallbackReturn &cb_return_code)
  {
    return trigger_transition(transition.id(), cb_return_code);
  }
  const State &trigger_transition(uint8_t transition_id)
  {
    LifecycleNodeInterface::CallbackReturn cb_return_code;
    return trigger_transition(transition_id, cb_return_code);
  }
  const State &trigger_transition(uint8_t transition_id, LifecycleNodeInterface::CallbackReturn &cb_return_code)
  {
    impl_->change_state(transition_id, nullptr, cb_return_code);
    return get_current_state();
  }

  const State &configure() { return trigger_transition(1); }
  const State &configure(LifecycleNodeInterface::CallbackReturn &cb_return_code)
  {
    return trigger_transition(1, cb_return_code);
  }
  const State &cleanup() { return trigger_transition(2); }
  const State &cleanup(LifecycleNodeInterface::CallbackReturn &cb_return_code)
  {
    return trigger_transition(2, cb_return_code);
  }
  const State &activate() { return trigger_transition(3); }
  const State &activate(LifecycleNodeInterface::CallbackReturn &cb_return_code)
  {
    return trigger_transition(3, cb_return_code);
  }
  const State &deactivate() { return trigger_transition(4); }
  const State &deactivate(LifecycleNodeInterface::CallbackReturn &cb_return_code)
  {
    return trigger_transition(4, cb_return_code);
  }
  // The shutdown transition of the current primary state (as rclcpp: by the label "shutdown").
  const State &shutdown()
  {
    LifecycleNodeInterface::CallbackReturn cb_return_code;
    return shutdown(cb_return_code);
  }
  const State &shutdown(LifecycleNodeInterface::CallbackReturn &cb_return_code)
  {
    impl_->change_state(0, "shutdown", cb_return_code);
    return get_current_state();
  }

  using LifecycleCallback = std::function<LifecycleNodeInterface::CallbackReturn(const State &)>;
  bool register_on_configure(LifecycleCallback fcn) { return impl_->register_callback(10, std::move(fcn)); }
  bool register_on_cleanup(LifecycleCallback fcn) { return impl_->register_callback(11, std::move(fcn)); }
  bool register_on_shutdown(LifecycleCallback fcn) { return impl_->register_callback(12, std::move(fcn)); }
  bool register_on_activate(LifecycleCallback fcn) { return impl_->register_callback(13, std::move(fcn)); }
  bool register_on_deactivate(LifecycleCallback fcn) { return impl_->register_callback(14, std::move(fcn)); }
  bool register_on_error(LifecycleCallback fcn) { return impl_->register_callback(15, std::move(fcn)); }

  // As rclcpp: the default on_activate()/on_deactivate() (de)activate the managed entities. An override
  // that should keep that calls LifecycleNode::on_activate(previous_state).
  CallbackReturn on_activate(const State &previous_state) override
  {
    (void)previous_state;
    for_each_managed_entity([](ManagedEntityInterface &e) { e.on_activate(); });
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const State &previous_state) override
  {
    (void)previous_state;
    for_each_managed_entity([](ManagedEntityInterface &e) { e.on_deactivate(); });
    return CallbackReturn::SUCCESS;
  }

protected:
  void add_managed_entity(std::weak_ptr<rclcpp_lifecycle::ManagedEntityInterface> managed_entity)
  {
    std::lock_guard<std::recursive_mutex> lock(impl_->mutex);
    impl_->managed_entities.push_back(std::move(managed_entity));
  }

  // As rclcpp (Jazzy): kept, timers are not managed by the state machine.
  void add_timer_handle(std::shared_ptr<rclcpp::TimerBase> timer)
  {
    std::lock_guard<std::recursive_mutex> lock(impl_->mutex);
    impl_->timers.push_back(std::move(timer));
  }

private:
  struct Impl
  {
    mutable std::recursive_mutex mutex;
    LifecycleNode *owner = nullptr;
    rclcpp::Logger logger{rclcpp::get_logger("rclcpp_lifecycle")};
    State current_state;
    std::map<uint8_t, LifecycleCallback> callbacks;
    std::vector<std::weak_ptr<ManagedEntityInterface>> managed_entities;
    std::vector<std::weak_ptr<rclcpp::TimerBase>> timers;
    std::shared_ptr<rclcpp::Publisher<lifecycle_msgs::msg::TransitionEvent>> event_publisher;

    bool register_callback(uint8_t state_id, LifecycleCallback fcn)
    {
      std::lock_guard<std::recursive_mutex> lock(mutex);
      callbacks[state_id] = std::move(fcn);
      return true;
    }

    static const detail::TransitionDesc *find(uint8_t from, uint8_t id, const char *label)
    {
      for (const auto &t : detail::lifecycle_transitions())
      {
        if (t.start != from) continue;
        if (label ? std::string(t.label) == label : t.id == id) return &t;
      }
      return nullptr;
    }

    void publish_event(const State &start, const State &goal)
    {
      if (!event_publisher) return;
      lifecycle_msgs::msg::TransitionEvent event;
      event.start_state.id = start.id();
      event.start_state.label = start.label();
      event.goal_state.id = goal.id();
      event.goal_state.label = goal.label();
      event_publisher->publish(event);
    }

    // Moves to the goal of the transition (by label, or by id when label is null); false (and a
    // warning, as rcl_lifecycle) when the current state has no such transition.
    bool trigger(uint8_t id, const char *label)
    {
      const auto *t = find(current_state.id(), id, label);
      if (!t)
      {
        if (label)
        {
          RCLCPP_WARN(rclcpp::get_logger("rcl_lifecycle"), "No transition matching %s found for current state %s",
                      label, current_state.label().c_str());
        }
        else
        {
          RCLCPP_WARN(rclcpp::get_logger("rcl_lifecycle"), "No transition matching %u found for current state %s",
                      static_cast<unsigned>(id), current_state.label().c_str());
        }
        return false;
      }
      const State start = current_state;
      current_state = detail::lifecycle_state(t->goal);
      publish_event(start, current_state);
      return true;
    }

    CallbackReturn execute_callback(uint8_t state_id, const State &previous_state)
    {
      auto it = callbacks.find(state_id);
      if (it == callbacks.end() || !it->second) return CallbackReturn::SUCCESS;
      try
      {
        return it->second(previous_state);
      }
      catch (const std::exception &e)
      {
        RCLCPP_ERROR(logger, "Caught exception in callback for transition %d", static_cast<int>(state_id));
        RCLCPP_ERROR(logger, "Original error: %s", e.what());
        return CallbackReturn::ERROR;
      }
    }

    static const char *label_for(CallbackReturn code)
    {
      switch (code)
      {
      case CallbackReturn::SUCCESS:
        return "transition_success";
      case CallbackReturn::FAILURE:
        return "transition_failure";
      default:
        return "transition_error";
      }
    }

    // rclcpp's LifecycleNodeInterfaceImpl::change_state(). cb_return_code is left unchanged when the
    // transition is not valid in the current state.
    bool change_state(uint8_t transition_id, const char *label, CallbackReturn &cb_return_code,
                      bool report_invalid_id = false)
    {
      std::lock_guard<std::recursive_mutex> lock(mutex);
      if (!owner) return false;
      const auto *t = find(current_state.id(), transition_id, label);
      const std::string transition_label = t ? t->label : "";
      const State initial_state = current_state;
      if (!trigger(transition_id, label))
      {
        // As rclcpp: a change_state request by id also reports rcl's error.
        if (report_invalid_id && !label)
        {
          RCLCPP_ERROR(logger, "Unable to start transition %u from current state %s: Transition is not registered.",
                       static_cast<unsigned>(transition_id), initial_state.label().c_str());
        }
        return false;
      }
      cb_return_code = execute_callback(current_state.id(), initial_state);
      if (!trigger(0, label_for(cb_return_code))) return false;
      if (cb_return_code == CallbackReturn::ERROR)
      {
        RCLCPP_WARN(logger, "Callback returned ERROR during the transition: %s", transition_label.c_str());
        const auto error_code = execute_callback(current_state.id(), initial_state);
        if (!trigger(0, label_for(error_code)))
        {
          RCLCPP_ERROR(logger, "Failed to call cleanup on error state");
          return false;
        }
      }
      return true;
    }
  };

  template <typename F>
  void for_each_managed_entity(F f)
  {
    std::vector<std::shared_ptr<ManagedEntityInterface>> entities;
    {
      std::lock_guard<std::recursive_mutex> lock(impl_->mutex);
      for (const auto &weak : impl_->managed_entities)
      {
        if (auto entity = weak.lock()) entities.push_back(std::move(entity));
      }
    }
    for (const auto &entity : entities) f(*entity);
  }

  static void fill(lifecycle_msgs::msg::State &out, uint8_t id)
  {
    out.id = id;
    out.label = detail::lifecycle_state_label(id);
  }

  static lifecycle_msgs::msg::TransitionDescription describe(const detail::TransitionDesc &t)
  {
    lifecycle_msgs::msg::TransitionDescription d;
    d.transition.id = t.id;
    d.transition.label = t.label;
    fill(d.start_state, t.start);
    fill(d.goal_state, t.goal);
    return d;
  }

  // The services and the topic of rclcpp_lifecycle's LifecycleNodeInterfaceImpl, named after the node.
  void init_communication_interface()
  {
    std::string base = node_->get_fully_qualified_name();
    if (base.empty() || base.back() != '/') base += '/';
    impl_->event_publisher =
        node_->template create_publisher<lifecycle_msgs::msg::TransitionEvent>(base + "transition_event", 10);
    std::weak_ptr<Impl> weak = impl_;
    using ChangeState = lifecycle_msgs::srv::ChangeState;
    using GetState = lifecycle_msgs::srv::GetState;
    using GetAvailableStates = lifecycle_msgs::srv::GetAvailableStates;
    using GetAvailableTransitions = lifecycle_msgs::srv::GetAvailableTransitions;
    services_.push_back(node_->template create_service<ChangeState>(
        base + "change_state",
        [weak](const std::shared_ptr<ChangeState::Request> req, std::shared_ptr<ChangeState::Response> resp) {
          resp->success = false;
          auto impl = weak.lock();
          if (!impl) return;
          // As rclcpp: a label takes precedence over the id (`ros2 service call` leaves the id 0).
          auto code = CallbackReturn::FAILURE;
          const bool ok = req->transition.label.empty()
                              ? impl->change_state(req->transition.id, nullptr, code, true)
                              : impl->change_state(0, req->transition.label.c_str(), code);
          resp->success = ok && code == CallbackReturn::SUCCESS;
        }));
    services_.push_back(node_->template create_service<GetState>(
        base + "get_state",
        [weak](const std::shared_ptr<GetState::Request>, std::shared_ptr<GetState::Response> resp) {
          auto impl = weak.lock();
          if (!impl) return;
          std::lock_guard<std::recursive_mutex> lock(impl->mutex);
          resp->current_state.id = impl->current_state.id();
          resp->current_state.label = impl->current_state.label();
        }));
    services_.push_back(node_->template create_service<GetAvailableStates>(
        base + "get_available_states",
        [](const std::shared_ptr<GetAvailableStates::Request>, std::shared_ptr<GetAvailableStates::Response> resp) {
          for (const auto &s : detail::lifecycle_states())
          {
            lifecycle_msgs::msg::State state;
            fill(state, s.id);
            resp->available_states.push_back(state);
          }
        }));
    services_.push_back(node_->template create_service<GetAvailableTransitions>(
        base + "get_available_transitions",
        [weak](const std::shared_ptr<GetAvailableTransitions::Request>,
               std::shared_ptr<GetAvailableTransitions::Response> resp) {
          auto impl = weak.lock();
          if (!impl) return;
          std::lock_guard<std::recursive_mutex> lock(impl->mutex);
          for (const auto &t : detail::lifecycle_transitions())
          {
            if (t.start == impl->current_state.id()) resp->available_transitions.push_back(describe(t));
          }
        }));
    services_.push_back(node_->template create_service<GetAvailableTransitions>(
        base + "get_transition_graph",
        [](const std::shared_ptr<GetAvailableTransitions::Request>,
           std::shared_ptr<GetAvailableTransitions::Response> resp) {
          for (const auto &t : detail::lifecycle_transitions()) resp->available_transitions.push_back(describe(t));
        }));
  }

  // The inner node as a type that depends on T: members that a backend may lack are looked up only
  // when the forwarding template is used.
  template <typename T>
  std::conditional_t<std::is_void<T>::value, rclcpp::Node, rclcpp::Node> &inner() const
  {
    return *node_;
  }

  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<Impl> impl_;
  std::vector<std::shared_ptr<void>> services_;
};
} // namespace rclcpp_lifecycle

#if defined(_WIN32)
#pragma pop_macro("ERROR")
#endif

#endif // RCLCPP_LIFECYCLE__LIFECYCLE_NODE_HPP_
