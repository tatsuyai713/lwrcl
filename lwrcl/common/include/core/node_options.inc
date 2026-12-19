    struct NodeOptions
    {
#include "core/node_options_ext.inc"
      bool use_intra_process_comms_ = false;
#ifdef LWRCL_MIDDLEWARE_NODE
      // On request/reply transports each service creates its own endpoints.
      // Preserve the default resource footprint of existing nodes.
      bool start_parameter_services_ = false;
      bool start_parameter_event_publisher_ = false;
#else
      bool start_parameter_services_ = true;
      bool start_parameter_event_publisher_ = true;
#endif
      bool allow_undeclared_parameters_ = false;
      bool automatically_declare_parameters_from_overrides_ = false;

      NodeOptions &set_use_intra_process_comms(bool value) { use_intra_process_comms_ = value; return *this; }
      NodeOptions &use_intra_process_comms(bool value) { use_intra_process_comms_ = value; return *this; }
      bool use_intra_process_comms() const { return use_intra_process_comms_; }

      NodeOptions &set_allow_undeclared_parameters(bool value) { allow_undeclared_parameters_ = value; return *this; }
      NodeOptions &allow_undeclared_parameters(bool value) { allow_undeclared_parameters_ = value; return *this; }
      bool allow_undeclared_parameters() const { return allow_undeclared_parameters_; }

      NodeOptions &start_parameter_services(bool value) { start_parameter_services_ = value; return *this; }
      bool start_parameter_services() const { return start_parameter_services_; }

      NodeOptions &start_parameter_event_publisher(bool value) { start_parameter_event_publisher_ = value; return *this; }
      bool start_parameter_event_publisher() const { return start_parameter_event_publisher_; }

      NodeOptions &automatically_declare_parameters_from_overrides(bool value) { automatically_declare_parameters_from_overrides_ = value; return *this; }
      bool automatically_declare_parameters_from_overrides() const { return automatically_declare_parameters_from_overrides_; }

      // Parameter values that take precedence over the params file and
      // command line, e.g. {Parameter("use_sim_time", true)}.
      NodeOptions &parameter_overrides(const std::vector<Parameter> &value)
      {
        parameter_overrides_ = value;
        return *this;
      }
      const std::vector<Parameter> &parameter_overrides() const { return parameter_overrides_; }

      // ROS arguments of this node, as rclcpp: {"--ros-args", "-p", "name:=value", "--params-file",
      // "file.yaml", "-r", "from:=to"}. Parameter and remapping arguments are used (see
      // core/node_options_ext.inc); an unknown ROS argument makes the node constructor throw.
      NodeOptions &arguments(const std::vector<std::string> &value)
      {
        arguments_ = value;
        return *this;
      }
      const std::vector<std::string> &arguments() const { return arguments_; }

      // false: the parameter file and "-p" arguments given to rclcpp::init() do not apply to this node.
      NodeOptions &use_global_arguments(bool value) { use_global_arguments_ = value; return *this; }
      bool use_global_arguments() const { return use_global_arguments_; }

      NodeOptions &parameter_event_qos(const QoS &value)
      {
        parameter_event_qos_ = value;
        return *this;
      }
      const QoS &parameter_event_qos() const { return parameter_event_qos_; }

      // Kept for rclcpp compatibility; the /parameter_events publisher uses parameter_event_qos() only.
      NodeOptions &parameter_event_publisher_options(const PublisherOptions &value)
      {
        parameter_event_publisher_options_ = value;
        return *this;
      }
      const PublisherOptions &parameter_event_publisher_options() const { return parameter_event_publisher_options_; }

      // rclcpp: the context of the node. LWRCL uses its domain id (InitOptions::set_domain_id) and,
      // for a context whose init() arguments name an enclave ("--ros-args --enclave <name>"), the
      // Native IPC graph that enclave names: a Zenoh program can so also have nodes on Native IPC
      // (see rclcpp/context.hpp). Set it after the context's init(): the node reads the context as
      // it is when this option is set. Without it (or with the default context) the node is on the
      // program's own middleware and domain.
      template <class ContextT>
      NodeOptions &context(const std::shared_ptr<ContextT> &value)
      {
        lwrcl_context_ = value;
        lwrcl_context_graph_ = value ? value->lwrcl_context_graph() : ::lwrcl::detail::ContextGraph{};
        return *this;
      }
      NodeOptions &context(std::nullptr_t)
      {
        lwrcl_context_.reset();
        lwrcl_context_graph_ = ::lwrcl::detail::ContextGraph{};
        return *this;
      }
      // The context set, or the global default context.
      template <class ContextT = ::rclcpp::Context>
      std::shared_ptr<ContextT> context() const
      {
        if (lwrcl_context_) return std::static_pointer_cast<ContextT>(lwrcl_context_);
        return ContextT::lwrcl_global_default_context();
      }
      const ::lwrcl::detail::ContextGraph &lwrcl_context_graph() const { return lwrcl_context_graph_; }

    private:
      std::shared_ptr<::rclcpp::Context> lwrcl_context_;
      ::lwrcl::detail::ContextGraph lwrcl_context_graph_;
      std::vector<Parameter> parameter_overrides_;
      std::vector<std::string> arguments_;
      bool use_global_arguments_ = true;
      QoS parameter_event_qos_ = ParameterEventsQoS();
      PublisherOptions parameter_event_publisher_options_;
    };
