#pragma once
#define LWRCL_CORE_NODE_INTERFACES_HPP_ 1

// rclcpp::node_interfaces (Node*Interface, NodeInterfaces<...>, get_node_*_interface()), the graph
// API types (TopicEndpointInfo, EndpointType, Event) and the Node members declared in
// core/node_interfaces_methods.inc. Included at the end of the backend's lwrcl.hpp (Zenoh, Native),
// after class Node is complete. Header-only.
//
// Design: every interface object is bound to an lwrcl::Node, the "node core" that owns the entities,
// parameters, clock and graph identity. Another node class (rclcpp_lifecycle::LifecycleNode) provides
// the same interfaces by returning those of the lwrcl::Node it is built on, e.g.
//   std::shared_ptr<rclcpp::node_interfaces::NodeBaseInterface> get_node_base_interface()
//   { return core_node_->get_node_base_interface(); }
// The interfaces are concrete classes (no virtual dispatch): the free functions that take them
// (rclcpp::create_timer, create_publisher, spin(base), Executor::add_node(base), ...) reach the
// node core through them.
//
// Graph discovery is enabled only in the all profile.
//  Zenoh: the whole domain, from the rmw_zenoh_cpp liveliness tokens (other processes, rmw_zenoh_cpp
//    nodes included): nodes, publishers, subscriptions, services and clients with their types, QoS,
//    type hashes; endpoint GIDs are derived from the session id and entity id the way LWRCL makes
//    publisher GIDs (equal to MessageInfo::get_rmw_message_info().publisher_gid for LWRCL
//    publishers; for rmw_zenoh_cpp entities they are LWRCL's own values, not rmw_zenoh_cpp's).
//  Native: peers sharing an IPC directory. QoS defaults and zero GIDs are reported.
//  wait_for_graph_change() polls the graph (every 10 ms) until it differs or the timeout passes.

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <functional>
#include <set>
#include <stdexcept>
#include <thread>
#include <tuple>
#include <type_traits>

#include "core/node_interfaces_fwd.hpp"
#include "core/graph_event.hpp"
#include "core/node_interface_access.hpp"

namespace lwrcl
{
  namespace core
  {
    template <class NodeT>
    std::map<std::string, std::vector<std::string>> names_and_types_by_node(
        const NodeT &node, const std::string &node_name, const std::string &node_namespace,
        const char *kind)
    {
      const auto entries = node.lwrcl_graph_entries();
      std::string ns = node_namespace.empty() ? "/" : node_namespace;
      bool found = false;
      std::map<std::string, std::set<std::string>> by_name;
      for (const auto &e : entries)
      {
        if (e.node_name != node_name || e.node_namespace != ns) continue;
        found = true;
        if (e.kind == kind && !e.topic.empty()) by_name[e.topic].insert(e.type);
      }
      if (!found)
        throw exceptions::RCLError(203, "Node name not found: ns='" + ns + "', name='" + node_name + "'",
                                   "failed to get names and types by node");
      std::map<std::string, std::vector<std::string>> out;
      for (const auto &kv : by_name) out[kv.first].assign(kv.second.begin(), kv.second.end());
      return out;
    }

    template <class NodeT>
    std::vector<TopicEndpointInfo> endpoints_info(const NodeT &node, const std::string &topic, bool no_mangle,
                                                  const char *kind, EndpointType type)
    {
      const std::string resolved = no_mangle ? topic : node.lwrcl_resolve_name(topic, false, true);
      std::vector<TopicEndpointInfo> out;
      for (const auto &e : node.lwrcl_graph_entries())
      {
        if (e.kind != kind || e.topic != resolved) continue;
        TopicEndpointInfo info;
        info.node_name() = e.node_name;
        info.node_namespace() = e.node_namespace;
        info.topic_type() = e.type;
        info.endpoint_type() = type;
        info.endpoint_gid() = e.gid;
        info.qos_profile() = e.qos;
        // "RIHS01_<64 hex>"
        if (e.type_hash.size() == 7 + 64 && e.type_hash.compare(0, 4, "RIHS") == 0)
        {
          info.topic_type_hash().version = static_cast<uint8_t>(std::atoi(e.type_hash.substr(4, 2).c_str()));
          for (size_t i = 0; i < 32; ++i)
            info.topic_type_hash().value[i] =
                static_cast<uint8_t>(std::strtoul(e.type_hash.substr(7 + i * 2, 2).c_str(), nullptr, 16));
        }
        out.push_back(std::move(info));
      }
      return out;
    }

    // Node identity for the Node constructors: "__node:=" / "__ns:=" remapping from
    // NodeOptions::arguments() and (when use_global_arguments()) rclcpp::init()'s arguments,
    // validated as rclcpp does. Unknown ROS arguments in NodeOptions::arguments() throw
    // UnknownROSArgsError. LWRCL's hidden /clock nodes keep their names.
    template <class Options>
    std::pair<std::string, std::string> node_identity(const std::string &name, const std::string &ns,
                                                      const Options &options)
    {
      std::string n = name;
      std::string s = ns;
      if (n.rfind("_lwrcl_clock_", 0) == 0)
      {
        if (s.empty()) s = "/";
        else if (s[0] != '/') s.insert(0, "/");
        return {n, s};
      }
      const RosArguments local = parse_ros_arguments(options.arguments());
      if (!local.unknown.empty())
      {
        auto unknown = local.unknown;
        throw exceptions::UnknownROSArgsError(std::move(unknown));
      }
      std::shared_ptr<const RosArguments> global;
      if (options.use_global_arguments()) global = global_arguments();
      resolve_node_identity(n, s, &local, global.get());
      return {n, s};
    }
  } // namespace core

  namespace node_interfaces
  {
    namespace detail
    {
      // Private Node state the interfaces use.
      struct NodeAccess
      {
        static Node::LwrclExtras &extras(Node &node) { return node.lwrcl_extras_; }
        static const Node::LwrclExtras &extras(const Node &node) { return node.lwrcl_extras_; }
      };
    } // namespace detail

    // Common base: the node core the interface is bound to.
    class NodeInterfaceBase
    {
    public:
      explicit NodeInterfaceBase(Node *node) : node_(node)
      {
        if (node_ == nullptr) throw std::invalid_argument("node interface needs a node");
      }
      virtual ~NodeInterfaceBase() = default;
      // LWRCL: the node core (not part of the rclcpp API).
      Node &lwrcl_node() const { return *node_; }

    protected:
      Node *node_;
    };

    class NodeBaseInterface : public NodeInterfaceBase
    {
    public:
      using SharedPtr = std::shared_ptr<NodeBaseInterface>;
      using WeakPtr = std::weak_ptr<NodeBaseInterface>;
      using CallbackGroupFunction = std::function<void(CallbackGroup::SharedPtr)>;
      using NodeInterfaceBase::NodeInterfaceBase;

      const char *get_name() const { return node_->get_name(); }
      const char *get_namespace() const { return node_->get_namespace(); }
      const char *get_fully_qualified_name() const { return node_->get_fully_qualified_name(); }

      // The groups are the node's own (sub-nodes: those of the node that runs their entities).
      CallbackGroup::SharedPtr create_callback_group(CallbackGroupType group_type,
                                                     bool automatically_add_to_executor_with_node = true)
      {
        return node_->create_callback_group(group_type, automatically_add_to_executor_with_node);
      }
      CallbackGroup::SharedPtr get_default_callback_group() { return node_->get_default_callback_group(); }
      bool callback_group_in_node(CallbackGroup::SharedPtr group)
      {
        return node_->lwrcl_entity_owner().callback_group_in_node(group);
      }
      void for_each_callback_group(const CallbackGroupFunction &func)
      {
        node_->lwrcl_entity_owner().for_each_callback_group([&](const CallbackGroup::SharedPtr &g) { func(g); });
      }
      std::atomic_bool &get_associated_with_executor_atomic()
      {
        return node_->lwrcl_entity_owner().get_associated_with_executor_atomic();
      }
      // Wakes the node's spin loop / executor (rclcpp's notify guard condition).
      void trigger_notify_guard_condition() { node_->lwrcl_wakeup(); }
      bool get_use_intra_process_default() const { return node_->get_node_options().use_intra_process_comms(); }
      bool get_enable_topic_statistics_default() const { return node_->get_node_options().enable_topic_statistics(); }
      std::string resolve_topic_or_service_name(const std::string &name, bool is_service,
                                                bool only_expand = false) const
      {
        return node_->lwrcl_resolve_name(name, is_service, only_expand);
      }
      // LWRCL: the node as a shared pointer (executors take nodes by shared pointer). Throws
      // std::bad_weak_ptr for a node that is not owned by a shared pointer.
      std::shared_ptr<Node> lwrcl_shared_node() const { return node_->shared_from_this(); }
    };

    class NodeClockInterface : public NodeInterfaceBase
    {
    public:
      using SharedPtr = std::shared_ptr<NodeClockInterface>;
      using WeakPtr = std::weak_ptr<NodeClockInterface>;
      using NodeInterfaceBase::NodeInterfaceBase;
      Clock::SharedPtr get_clock() { return node_->get_clock(); }
      Clock::ConstSharedPtr get_clock() const { return node_->get_clock(); }
    };

    class NodeLoggingInterface : public NodeInterfaceBase
    {
    public:
      using SharedPtr = std::shared_ptr<NodeLoggingInterface>;
      using WeakPtr = std::weak_ptr<NodeLoggingInterface>;
      using NodeInterfaceBase::NodeInterfaceBase;
      Logger get_logger() const { return node_->get_logger(); }
      const char *get_logger_name() const { return node_->get_logger().get_name(); }
      // LWRCL has no logger services (get_logger_levels / set_logger_levels): accepted, no effect.
      template <class Services>
      void create_logger_services(Services)
      {
      }
    };

    class NodeTimersInterface : public NodeInterfaceBase
    {
    public:
      using SharedPtr = std::shared_ptr<NodeTimersInterface>;
      using WeakPtr = std::weak_ptr<NodeTimersInterface>;
      using NodeInterfaceBase::NodeInterfaceBase;
      // The node runs the timer (with its other callbacks). The group is accepted (see CallbackGroup).
      void add_timer(TimerBase::SharedPtr timer, CallbackGroup::SharedPtr callback_group)
      {
        if (!timer) throw std::invalid_argument("timer is null");
        auto &owner = node_->lwrcl_entity_owner();
        if (callback_group && !owner.lwrcl_has_callback_group(callback_group))
          throw std::invalid_argument("Callback group does not belong to this node");
        timer->lwrcl_bind_callback_group(owner.lwrcl_entity_group(callback_group), owner.lwrcl_callback_mutex());
        owner.lwrcl_add_timer(std::move(timer));
      }
    };

    class NodeTopicsInterface : public NodeInterfaceBase
    {
    public:
      using SharedPtr = std::shared_ptr<NodeTopicsInterface>;
      using WeakPtr = std::weak_ptr<NodeTopicsInterface>;
      explicit NodeTopicsInterface(Node *node)
          : NodeInterfaceBase(node), base_(std::make_shared<NodeBaseInterface>(node)),
            timers_(std::make_shared<NodeTimersInterface>(node))
      {
      }
      std::string resolve_topic_name(const std::string &name, bool only_expand = false) const
      {
        return node_->lwrcl_resolve_name(name, false, only_expand);
      }
      NodeBaseInterface *get_node_base_interface() const { return base_.get(); }
      NodeTimersInterface *get_node_timers_interface() const { return timers_.get(); }

    private:
      std::shared_ptr<NodeBaseInterface> base_;
      std::shared_ptr<NodeTimersInterface> timers_;
    };

    class NodeServicesInterface : public NodeInterfaceBase
    {
    public:
      using SharedPtr = std::shared_ptr<NodeServicesInterface>;
      using WeakPtr = std::weak_ptr<NodeServicesInterface>;
      using NodeInterfaceBase::NodeInterfaceBase;
      std::string resolve_service_name(const std::string &name, bool only_expand = false) const
      {
        return node_->lwrcl_resolve_name(name, true, only_expand);
      }
    };

    class NodeGraphInterface : public NodeInterfaceBase
    {
    public:
      using SharedPtr = std::shared_ptr<NodeGraphInterface>;
      using WeakPtr = std::weak_ptr<NodeGraphInterface>;
      using NodeInterfaceBase::NodeInterfaceBase;
      std::map<std::string, std::vector<std::string>> get_topic_names_and_types(bool no_demangle = false) const
      {
        (void)no_demangle;
        return node_->get_topic_names_and_types();
      }
      std::map<std::string, std::vector<std::string>> get_service_names_and_types() const
      {
        return node_->get_service_names_and_types();
      }
      std::map<std::string, std::vector<std::string>> get_service_names_and_types_by_node(
          const std::string &node_name, const std::string &namespace_) const
      {
        return node_->get_service_names_and_types_by_node(node_name, namespace_);
      }
      std::map<std::string, std::vector<std::string>> get_client_names_and_types_by_node(
          const std::string &node_name, const std::string &namespace_) const
      {
        return node_->get_client_names_and_types_by_node(node_name, namespace_);
      }
      std::map<std::string, std::vector<std::string>> get_publisher_names_and_types_by_node(
          const std::string &node_name, const std::string &namespace_, bool no_demangle = false) const
      {
        return node_->get_publisher_names_and_types_by_node(node_name, namespace_, no_demangle);
      }
      std::map<std::string, std::vector<std::string>> get_subscriber_names_and_types_by_node(
          const std::string &node_name, const std::string &namespace_, bool no_demangle = false) const
      {
        return node_->get_subscriber_names_and_types_by_node(node_name, namespace_, no_demangle);
      }
      std::vector<std::string> get_node_names() const { return node_->get_node_names(); }
      std::vector<std::tuple<std::string, std::string, std::string>> get_node_names_with_enclaves() const
      {
        std::vector<std::tuple<std::string, std::string, std::string>> out;
        for (const auto &p : node_->get_node_names_and_namespaces()) out.emplace_back(p.first, p.second, "/");
        return out;
      }
      std::vector<std::pair<std::string, std::string>> get_node_names_and_namespaces() const
      {
        return node_->get_node_names_and_namespaces();
      }
      size_t count_publishers(const std::string &topic_name) const { return node_->count_publishers(topic_name); }
      size_t count_subscribers(const std::string &topic_name) const { return node_->count_subscribers(topic_name); }
      size_t count_clients(const std::string &service_name) const { return node_->count_clients(service_name); }
      size_t count_services(const std::string &service_name) const { return node_->count_services(service_name); }
      void notify_graph_change() {}
      void notify_shutdown() {}
      Event::SharedPtr get_graph_event() { return node_->get_graph_event(); }
      void wait_for_graph_change(Event::SharedPtr event, std::chrono::nanoseconds timeout)
      {
        node_->wait_for_graph_change(std::move(event), timeout);
      }
      size_t count_graph_users() const
      {
        const auto &x = detail::NodeAccess::extras(*node_);
        std::lock_guard<std::mutex> lock(const_cast<std::mutex &>(x.mutex));
        size_t n = 0;
        for (const auto &e : x.graph_events) n += e.expired() ? 0 : 1;
        return n;
      }
      std::vector<TopicEndpointInfo> get_publishers_info_by_topic(const std::string &topic_name,
                                                                  bool no_mangle = false) const
      {
        return node_->get_publishers_info_by_topic(topic_name, no_mangle);
      }
      std::vector<TopicEndpointInfo> get_subscriptions_info_by_topic(const std::string &topic_name,
                                                                     bool no_mangle = false) const
      {
        return node_->get_subscriptions_info_by_topic(topic_name, no_mangle);
      }
    };

    // Forwards to the node's parameter API (whatever overloads the node has), so it follows that API.
    class NodeParametersInterface : public NodeInterfaceBase
    {
    public:
      using SharedPtr = std::shared_ptr<NodeParametersInterface>;
      using WeakPtr = std::weak_ptr<NodeParametersInterface>;
      using OnSetParametersCallbackHandle = node_interfaces::OnSetParametersCallbackHandle;
      using PreSetParametersCallbackHandle = node_interfaces::PreSetParametersCallbackHandle;
      using PostSetParametersCallbackHandle = node_interfaces::PostSetParametersCallbackHandle;
      using NodeInterfaceBase::NodeInterfaceBase;

      // The node type is made dependent so that a missing node method fails only when used.
      template <class T, class...>
      struct dependent
      {
        using type = T;
      };
#define LWRCL_FORWARD_TO_NODE(name)                                                      \
  template <class... A>                                                                  \
  decltype(auto) name(A &&...a)                                                          \
  {                                                                                      \
    return static_cast<typename dependent<Node, A...>::type *>(node_)->name(std::forward<A>(a)...); \
  }                                                                                      \
  template <class... A>                                                                  \
  decltype(auto) name(A &&...a) const                                                    \
  {                                                                                      \
    return static_cast<const typename dependent<Node, A...>::type *>(node_)->name(std::forward<A>(a)...); \
  }
      LWRCL_FORWARD_TO_NODE(declare_parameter)
      LWRCL_FORWARD_TO_NODE(undeclare_parameter)
      LWRCL_FORWARD_TO_NODE(has_parameter)
      LWRCL_FORWARD_TO_NODE(set_parameters)
      LWRCL_FORWARD_TO_NODE(set_parameters_atomically)
      LWRCL_FORWARD_TO_NODE(get_parameters)
      LWRCL_FORWARD_TO_NODE(get_parameter)
      LWRCL_FORWARD_TO_NODE(describe_parameters)
      LWRCL_FORWARD_TO_NODE(get_parameter_types)
      LWRCL_FORWARD_TO_NODE(list_parameters)
      LWRCL_FORWARD_TO_NODE(add_pre_set_parameters_callback)
      LWRCL_FORWARD_TO_NODE(add_on_set_parameters_callback)
      LWRCL_FORWARD_TO_NODE(add_post_set_parameters_callback)
      LWRCL_FORWARD_TO_NODE(remove_pre_set_parameters_callback)
      LWRCL_FORWARD_TO_NODE(remove_on_set_parameters_callback)
      LWRCL_FORWARD_TO_NODE(remove_post_set_parameters_callback)
      LWRCL_FORWARD_TO_NODE(get_parameter_overrides)
#undef LWRCL_FORWARD_TO_NODE

      // Braced lists ({Parameter(...)}, {"a", "b"}) cannot go through the forwarding templates.
      decltype(auto) set_parameters(const std::vector<Parameter> &parameters) { return node_->set_parameters(parameters); }
      decltype(auto) set_parameters_atomically(const std::vector<Parameter> &parameters)
      {
        return node_->set_parameters_atomically(parameters);
      }
      decltype(auto) get_parameters(const std::vector<std::string> &names) const
      {
        return static_cast<const Node *>(node_)->get_parameters(names);
      }

      // rclcpp's get_parameters_by_prefix(prefix, map<string, Parameter>&).
      bool get_parameters_by_prefix(const std::string &prefix, std::map<std::string, Parameter> &parameters) const
      {
        return static_cast<const Node *>(node_)->get_parameters(prefix, parameters);
      }
    };

    // LWRCL starts the /clock subscription of use_sim_time itself (see TimeSource): nothing to call.
    class NodeTimeSourceInterface : public NodeInterfaceBase
    {
    public:
      using SharedPtr = std::shared_ptr<NodeTimeSourceInterface>;
      using WeakPtr = std::weak_ptr<NodeTimeSourceInterface>;
      using NodeInterfaceBase::NodeInterfaceBase;
    };

    // rclcpp Waitables are not supported by LWRCL nodes: the interface exists for code that only
    // passes it along (add_waitable/remove_waitable are absent: a call does not compile).
    class NodeWaitablesInterface : public NodeInterfaceBase
    {
    public:
      using SharedPtr = std::shared_ptr<NodeWaitablesInterface>;
      using WeakPtr = std::weak_ptr<NodeWaitablesInterface>;
      using NodeInterfaceBase::NodeInterfaceBase;
    };

    // No ~/get_type_description service in LWRCL.
    class NodeTypeDescriptionsInterface : public NodeInterfaceBase
    {
    public:
      using SharedPtr = std::shared_ptr<NodeTypeDescriptionsInterface>;
      using WeakPtr = std::weak_ptr<NodeTypeDescriptionsInterface>;
      using NodeInterfaceBase::NodeInterfaceBase;
    };

    // rclcpp::node_interfaces::NodeInterfaces<Interfaces...>: holds the named interfaces of a node.
    template <class... Interfaces>
    class NodeInterfaces
    {
      template <class I>
      static std::shared_ptr<I> take(Node &node)
      {
        if constexpr (std::is_same<I, NodeBaseInterface>::value) return node.get_node_base_interface();
        else if constexpr (std::is_same<I, NodeClockInterface>::value) return node.get_node_clock_interface();
        else if constexpr (std::is_same<I, NodeGraphInterface>::value) return node.get_node_graph_interface();
        else if constexpr (std::is_same<I, NodeLoggingInterface>::value) return node.get_node_logging_interface();
        else if constexpr (std::is_same<I, NodeTimersInterface>::value) return node.get_node_timers_interface();
        else if constexpr (std::is_same<I, NodeTopicsInterface>::value) return node.get_node_topics_interface();
        else if constexpr (std::is_same<I, NodeServicesInterface>::value) return node.get_node_services_interface();
        else if constexpr (std::is_same<I, NodeParametersInterface>::value) return node.get_node_parameters_interface();
        else if constexpr (std::is_same<I, NodeTimeSourceInterface>::value) return node.get_node_time_source_interface();
        else if constexpr (std::is_same<I, NodeWaitablesInterface>::value) return node.get_node_waitables_interface();
        else return node.get_node_type_descriptions_interface();
      }

    public:
      template <class NodeT>
      NodeInterfaces(NodeT &&node) // NOLINT implicit, as rclcpp
          : interfaces_(take<Interfaces>(lwrcl_core(detail::deref(std::forward<NodeT>(node))))...)
      {
      }
      NodeInterfaces(std::shared_ptr<Interfaces>... interfaces) : interfaces_(std::move(interfaces)...) {}

      template <class I>
      std::shared_ptr<I> get() const { return std::get<std::shared_ptr<I>>(interfaces_); }

#define LWRCL_NODE_INTERFACES_GETTER(Name, method)                       \
  template <class Self = NodeInterfaces>                                 \
  std::shared_ptr<Name> method() const                                   \
  {                                                                      \
    return std::get<std::shared_ptr<Name>>(interfaces_);                 \
  }
      LWRCL_NODE_INTERFACES_GETTER(NodeBaseInterface, get_node_base_interface)
      LWRCL_NODE_INTERFACES_GETTER(NodeClockInterface, get_node_clock_interface)
      LWRCL_NODE_INTERFACES_GETTER(NodeGraphInterface, get_node_graph_interface)
      LWRCL_NODE_INTERFACES_GETTER(NodeLoggingInterface, get_node_logging_interface)
      LWRCL_NODE_INTERFACES_GETTER(NodeTimersInterface, get_node_timers_interface)
      LWRCL_NODE_INTERFACES_GETTER(NodeTopicsInterface, get_node_topics_interface)
      LWRCL_NODE_INTERFACES_GETTER(NodeServicesInterface, get_node_services_interface)
      LWRCL_NODE_INTERFACES_GETTER(NodeParametersInterface, get_node_parameters_interface)
      LWRCL_NODE_INTERFACES_GETTER(NodeTimeSourceInterface, get_node_time_source_interface)
      LWRCL_NODE_INTERFACES_GETTER(NodeWaitablesInterface, get_node_waitables_interface)
      LWRCL_NODE_INTERFACES_GETTER(NodeTypeDescriptionsInterface, get_node_type_descriptions_interface)
#undef LWRCL_NODE_INTERFACES_GETTER

    private:
      // The node core of a node-like object: an lwrcl::Node, or any class with
      // get_node_base_interface() (e.g. a LifecycleNode).
      template <class NodeT>
      static Node &lwrcl_core(NodeT &node)
      {
        if constexpr (std::is_base_of<Node, std::decay_t<NodeT>>::value) return node;
        else return node.get_node_base_interface()->lwrcl_node();
      }
      std::tuple<std::shared_ptr<Interfaces>...> interfaces_;
    };
  } // namespace node_interfaces

  // ---- Node members (core/node_interfaces_methods.inc) ----
#define LWRCL_NODE_INTERFACE_GETTER(Name, method) \
  inline std::shared_ptr<node_interfaces::Name> Node::method() { return std::make_shared<node_interfaces::Name>(this); }
  LWRCL_NODE_INTERFACE_GETTER(NodeBaseInterface, get_node_base_interface)
  LWRCL_NODE_INTERFACE_GETTER(NodeClockInterface, get_node_clock_interface)
  LWRCL_NODE_INTERFACE_GETTER(NodeGraphInterface, get_node_graph_interface)
  LWRCL_NODE_INTERFACE_GETTER(NodeLoggingInterface, get_node_logging_interface)
  LWRCL_NODE_INTERFACE_GETTER(NodeTimersInterface, get_node_timers_interface)
  LWRCL_NODE_INTERFACE_GETTER(NodeTopicsInterface, get_node_topics_interface)
  LWRCL_NODE_INTERFACE_GETTER(NodeServicesInterface, get_node_services_interface)
  LWRCL_NODE_INTERFACE_GETTER(NodeParametersInterface, get_node_parameters_interface)
  LWRCL_NODE_INTERFACE_GETTER(NodeTimeSourceInterface, get_node_time_source_interface)
  LWRCL_NODE_INTERFACE_GETTER(NodeWaitablesInterface, get_node_waitables_interface)
  LWRCL_NODE_INTERFACE_GETTER(NodeTypeDescriptionsInterface, get_node_type_descriptions_interface)
#undef LWRCL_NODE_INTERFACE_GETTER

  inline std::string Node::lwrcl_resolve_name(const std::string &name, bool is_service, bool only_expand) const
  {
    auto &x = const_cast<LwrclExtras &>(lwrcl_extras_);
    std::shared_ptr<const core::RosArguments> local;
    {
      std::lock_guard<std::mutex> lock(x.mutex);
      if (!x.arguments) x.arguments = std::make_shared<core::RosArguments>(
                            core::parse_ros_arguments(get_node_options().arguments()));
      local = x.arguments;
    }
    std::shared_ptr<const core::RosArguments> global;
    if (get_node_options().use_global_arguments()) global = core::global_arguments();
    const std::string extended = core::extend_name_with_sub_namespace(name, x.sub_namespace);
    return core::resolve_topic_or_service_name(extended, is_service, only_expand, get_name(), get_namespace(),
                                               local.get(), global.get());
  }

  inline void Node::lwrcl_add_timer(std::shared_ptr<TimerBase> timer)
  {
    Node &owner = lwrcl_entity_owner();
    {
      std::lock_guard<std::mutex> lock(owner.timer_list_mutex_);
      owner.timer_list_.push_front(std::move(timer));
      owner.entity_generation_.fetch_add(1, std::memory_order_acq_rel);
    }
    owner.notify_spin_wakeup();
  }

  inline std::shared_ptr<Node> Node::create_sub_node(const std::string &sub_namespace)
  {
    if (sub_namespace.empty())
      throw exceptions::NameValidationError("sub_namespace", sub_namespace.c_str(),
                                            "sub-nodes should not extend nodes by an empty sub-namespace", 0);
    if (sub_namespace.front() == '/')
      throw exceptions::NameValidationError("sub_namespace", sub_namespace.c_str(),
                                            "a sub-namespace should not have a leading /", 0);
    const std::string sub = lwrcl_extras_.sub_namespace.empty() ? sub_namespace
                                                                 : lwrcl_extras_.sub_namespace + "/" + sub_namespace;
    // The effective namespace must be a valid namespace.
    const std::string effective = core::join_namespace(get_namespace(), sub);
    core::validate_namespace(effective);
    // The sub-node's own identity must not be remapped again.
    NodeOptions options = get_node_options();
    options.arguments({}).use_global_arguments(false);
    auto node = std::make_shared<Node>(get_name(), get_namespace(), options);
    node->lwrcl_extras_.parent = lwrcl_extras_.parent ? lwrcl_extras_.parent : shared_from_this();
    node->lwrcl_extras_.sub_namespace = sub;
    node->lwrcl_extras_.effective_namespace = effective;
    {
      // Remapping follows the parent's arguments.
      std::lock_guard<std::mutex> lock(node->lwrcl_extras_.mutex);
      node->lwrcl_extras_.arguments =
          std::make_shared<core::RosArguments>(core::parse_ros_arguments(get_node_options().arguments()));
    }
    return node;
  }

  inline const std::string &Node::get_sub_namespace() const { return lwrcl_extras_.sub_namespace; }

  inline const std::string &Node::get_effective_namespace() const
  {
    if (lwrcl_extras_.effective_namespace.empty())
    {
      auto &x = const_cast<LwrclExtras &>(lwrcl_extras_);
      std::lock_guard<std::mutex> lock(x.mutex);
      if (x.effective_namespace.empty()) x.effective_namespace = get_namespace();
    }
    return lwrcl_extras_.effective_namespace;
  }

  inline std::map<std::string, std::vector<std::string>> Node::get_service_names_and_types_by_node(
      const std::string &node_name, const std::string &namespace_) const
  {
    return core::names_and_types_by_node(*this, node_name, namespace_, "SS");
  }
  inline std::map<std::string, std::vector<std::string>> Node::get_client_names_and_types_by_node(
      const std::string &node_name, const std::string &namespace_) const
  {
    return core::names_and_types_by_node(*this, node_name, namespace_, "SC");
  }
  inline std::map<std::string, std::vector<std::string>> Node::get_publisher_names_and_types_by_node(
      const std::string &node_name, const std::string &namespace_, bool) const
  {
    return core::names_and_types_by_node(*this, node_name, namespace_, "MP");
  }
  inline std::map<std::string, std::vector<std::string>> Node::get_subscriber_names_and_types_by_node(
      const std::string &node_name, const std::string &namespace_, bool) const
  {
    return core::names_and_types_by_node(*this, node_name, namespace_, "MS");
  }

  inline std::vector<std::pair<std::string, std::string>> Node::get_node_names_and_namespaces() const
  {
    std::set<std::pair<std::string, std::string>> found;
    for (const auto &e : lwrcl_graph_entries())
      if (e.kind == "NN") found.emplace(e.node_name, e.node_namespace);
    return std::vector<std::pair<std::string, std::string>>(found.begin(), found.end());
  }

  inline std::vector<TopicEndpointInfo> Node::get_publishers_info_by_topic(const std::string &topic_name,
                                                                           bool no_mangle) const
  {
    return core::endpoints_info(*this, topic_name, no_mangle, "MP", EndpointType::Publisher);
  }

  inline std::vector<TopicEndpointInfo> Node::get_subscriptions_info_by_topic(const std::string &topic_name,
                                                                              bool no_mangle) const
  {
    return core::endpoints_info(*this, topic_name, no_mangle, "MS", EndpointType::Subscription);
  }

  inline std::shared_ptr<Event> Node::get_graph_event()
  {
    auto event = std::make_shared<Event>();
    std::lock_guard<std::mutex> lock(lwrcl_extras_.mutex);
    auto &events = lwrcl_extras_.graph_events;
    events.erase(std::remove_if(events.begin(), events.end(), [](const std::weak_ptr<Event> &e) { return e.expired(); }),
                 events.end());
    events.push_back(event);
    return event;
  }

  inline void Node::wait_for_graph_change(std::shared_ptr<Event> event, std::chrono::nanoseconds timeout)
  {
    if (!event) throw exceptions::InvalidEventError();
    {
      std::lock_guard<std::mutex> lock(lwrcl_extras_.mutex);
      bool registered = false;
      for (const auto &e : lwrcl_extras_.graph_events) registered = registered || e.lock() == event;
      if (!registered) throw exceptions::EventNotRegisteredError();
    }
    wait_for_discovery(event, timeout, [] { return ok(); });
  }
} // namespace lwrcl
