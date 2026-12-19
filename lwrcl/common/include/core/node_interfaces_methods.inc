    // ---------------------------------------------------------------------------------------------
    // rclcpp::Node's node interfaces, sub-nodes and graph API (inside class Node; defined in
    // core/node_interfaces.hpp). Each get_node_*_interface() returns a new interface object bound to
    // this node; it must not outlive the node (as rclcpp's interfaces must not outlive their node).
    // ---------------------------------------------------------------------------------------------
  public:
    std::shared_ptr<node_interfaces::NodeBaseInterface> get_node_base_interface();
    std::shared_ptr<node_interfaces::NodeClockInterface> get_node_clock_interface();
    std::shared_ptr<node_interfaces::NodeGraphInterface> get_node_graph_interface();
    std::shared_ptr<node_interfaces::NodeLoggingInterface> get_node_logging_interface();
    std::shared_ptr<node_interfaces::NodeTimersInterface> get_node_timers_interface();
    std::shared_ptr<node_interfaces::NodeTopicsInterface> get_node_topics_interface();
    std::shared_ptr<node_interfaces::NodeServicesInterface> get_node_services_interface();
    std::shared_ptr<node_interfaces::NodeParametersInterface> get_node_parameters_interface();
    std::shared_ptr<node_interfaces::NodeTimeSourceInterface> get_node_time_source_interface();
    std::shared_ptr<node_interfaces::NodeWaitablesInterface> get_node_waitables_interface();
    std::shared_ptr<node_interfaces::NodeTypeDescriptionsInterface> get_node_type_descriptions_interface();

    // rclcpp sub-nodes: relative topic and service names of the sub-node get the sub-namespace in
    // front; its publishers, subscriptions, services, clients and timers belong to (and are spun
    // with) the parent node. LWRCL difference: the sub-node is a node object of its own, so it also
    // appears in the ROS graph under the parent's name, and its parameters are its own.
    std::shared_ptr<Node> create_sub_node(const std::string &sub_namespace);
    const std::string &get_sub_namespace() const;
    const std::string &get_effective_namespace() const;

    // Graph API (see core/node_interfaces.hpp for what each backend can see).
    std::map<std::string, std::vector<std::string>> get_service_names_and_types_by_node(
        const std::string &node_name, const std::string &namespace_) const;
    std::map<std::string, std::vector<std::string>> get_client_names_and_types_by_node(
        const std::string &node_name, const std::string &namespace_) const;
    std::map<std::string, std::vector<std::string>> get_publisher_names_and_types_by_node(
        const std::string &node_name, const std::string &namespace_, bool no_demangle = false) const;
    std::map<std::string, std::vector<std::string>> get_subscriber_names_and_types_by_node(
        const std::string &node_name, const std::string &namespace_, bool no_demangle = false) const;
    std::vector<std::pair<std::string, std::string>> get_node_names_and_namespaces() const;
    std::vector<TopicEndpointInfo> get_publishers_info_by_topic(const std::string &topic_name,
                                                                bool no_mangle = false) const;
    std::vector<TopicEndpointInfo> get_subscriptions_info_by_topic(const std::string &topic_name,
                                                                   bool no_mangle = false) const;
    std::shared_ptr<Event> get_graph_event();
    void wait_for_graph_change(std::shared_ptr<Event> event, std::chrono::nanoseconds timeout);
#ifdef LWRCL_NATIVE_IPC
    // Records a service or client of the parent (owner) node in the process graph, returns it.
    template <class T, class Endpoint>
    std::shared_ptr<Endpoint> lwrcl_registered_endpoint(core::EndpointKind kind, const std::string &name,
                                                        std::shared_ptr<Endpoint> endpoint)
    {
      core::LocalGraph::Endpoint e;
      e.kind = kind;
      e.node = lwrcl_entity_owner().get_fully_qualified_name();
      e.topic = name;
      e.type = core::ros_type_name<T>();
      e.alive = std::static_pointer_cast<const void>(endpoint);
      core::LocalGraph::instance().add_endpoint(std::move(e));
      return endpoint;
    }
    size_t count_services(const std::string &service_name) const;
    size_t count_clients(const std::string &service_name) const;
    std::map<std::string, std::vector<std::string>> get_service_names_and_types() const;
#endif

    // LWRCL internals used by the interfaces above (not part of the rclcpp API).
    std::string lwrcl_resolve_name(const std::string &name, bool is_service, bool only_expand = false) const;
    Node &lwrcl_entity_owner() { return lwrcl_extras_.parent ? *lwrcl_extras_.parent : *this; }
    void lwrcl_add_timer(std::shared_ptr<TimerBase> timer);
    std::shared_ptr<std::mutex> lwrcl_callback_mutex() const { return callback_mutex_; }
    void lwrcl_wakeup() { notify_spin_wakeup(); }

  private:
    struct LwrclExtras
    {
      std::shared_ptr<Node> parent; // sub-nodes: the node that owns the entities
      std::string sub_namespace;
      std::string effective_namespace; // empty: get_namespace()
      std::mutex mutex;                // guards the members below
      std::vector<std::weak_ptr<Event>> graph_events;
      std::shared_ptr<const core::RosArguments> arguments; // parsed NodeOptions::arguments()
    };
    LwrclExtras lwrcl_extras_;
    friend struct node_interfaces::detail::NodeAccess;

  public:
