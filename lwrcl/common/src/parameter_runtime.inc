  // ---------------------------------------------------------------------------------------------
  // rclcpp parameter infrastructure of a node (included by the Zenoh and Native lwrcl.cpp):
  // overrides from NodeOptions::arguments(), list/describe/get_parameter_types, the six parameter
  // services and /parameter_events.
  //
  // Cost per node (start_parameter_services / start_parameter_event_publisher, both default true):
  //  - Zenoh: 6 queryables + 6 liveliness tokens, 1 publisher + token. No thread per node: requests
  //    of every node of the process are handled by ONE worker thread, started on the first request.
  //    Nothing runs unless a parameter request arrives or a parameter changes.
  //  - Native: ONE service subscription on the node carrying the six services (one socket, one
  //    non-blocking poll per executor pass; handled by the node's executor, as rclcpp). The
  //    /parameter_events publisher is created on the first parameter change. No thread.
  //  - No cost on publish/subscribe/timer paths.
  // ---------------------------------------------------------------------------------------------
  namespace detail
  {
    namespace parameter_runtime
    {
      template <class T>
      struct type_tag
      {
        using type = T;
      };

      inline parameter_wire::ParameterValue to_wire_value(const Parameter &p)
      {
        return parameter_msg::value_from_parameter<parameter_wire::ParameterValue>(p);
      }
      inline parameter_wire::Parameter to_wire(const Parameter &p)
      {
        return parameter_msg::parameter_to_msg<parameter_wire::Parameter>(p);
      }
      inline Parameter from_wire(const std::string &name, const parameter_wire::ParameterValue &v)
      {
        return parameter_msg::parameter_from_value(name, v);
      }

      inline parameter_wire::ParameterDescriptor to_wire(const rcl_interfaces::msg::ParameterDescriptor &d)
      {
        parameter_wire::ParameterDescriptor w;
        w.name = d.name;
        w.type = d.type;
        w.description = d.description;
        w.additional_constraints = d.additional_constraints;
        w.read_only = d.read_only;
        w.dynamic_typing = d.dynamic_typing;
        for (const auto &r : d.floating_point_range) w.floating_point_range.push_back({r.from_value, r.to_value, r.step});
        for (const auto &r : d.integer_range) w.integer_range.push_back({r.from_value, r.to_value, r.step});
        return w;
      }

      inline parameter_wire::SetParametersResult to_wire(const ::lwrcl::SetParametersResult &r)
      {
        parameter_wire::SetParametersResult w;
        w.successful = r.successful;
        w.reason = r.reason;
        return w;
      }

      // The six services, as rclcpp's ParameterService (Jazzy): undeclared names give an empty
      // response (get/get_types/describe) or an unsuccessful result whose reason is the exception text.
      inline void handle(Node &node, const parameter_wire::ListParameters_Request &req,
                         parameter_wire::ListParameters_Response &resp)
      {
        auto r = node.list_parameters(req.prefixes, req.depth);
        resp.result.names = std::move(r.names);
        resp.result.prefixes = std::move(r.prefixes);
      }
      inline void handle(Node &node, const parameter_wire::GetParameters_Request &req,
                         parameter_wire::GetParameters_Response &resp)
      {
        try
        {
          for (const auto &p : node.get_parameters(req.names)) resp.values.push_back(to_wire_value(p));
        }
        catch (const exceptions::ParameterNotDeclaredException &)
        {
          resp.values.clear();
        }
      }
      inline void handle(Node &node, const parameter_wire::GetParameterTypes_Request &req,
                         parameter_wire::GetParameterTypes_Response &resp)
      {
        try
        {
          resp.types = node.get_parameter_types(req.names);
        }
        catch (const exceptions::ParameterNotDeclaredException &)
        {
          resp.types.clear();
        }
      }
      inline parameter_wire::SetParametersResult set_one(Node &node, const std::vector<Parameter> &parameters)
      {
        try
        {
          return to_wire(node.set_parameters_atomically(parameters));
        }
        catch (const std::exception &e)
        {
          parameter_wire::SetParametersResult r;
          r.successful = false;
          r.reason = e.what();
          return r;
        }
      }
      inline void handle(Node &node, const parameter_wire::SetParameters_Request &req,
                         parameter_wire::SetParameters_Response &resp)
      {
        for (const auto &p : req.parameters) resp.results.push_back(set_one(node, {from_wire(p.name, p.value)}));
      }
      inline void handle(Node &node, const parameter_wire::SetParametersAtomically_Request &req,
                         parameter_wire::SetParametersAtomically_Response &resp)
      {
        std::vector<Parameter> parameters;
        for (const auto &p : req.parameters) parameters.push_back(from_wire(p.name, p.value));
        resp.result = set_one(node, parameters);
      }
      inline void handle(Node &node, const parameter_wire::DescribeParameters_Request &req,
                         parameter_wire::DescribeParameters_Response &resp)
      {
        try
        {
          for (const auto &d : node.describe_parameters(req.names)) resp.descriptors.push_back(to_wire(d));
        }
        catch (const exceptions::ParameterNotDeclaredException &)
        {
          resp.descriptors.clear();
        }
      }

      template <class Service>
      void serve(Node &node, const typename Service::Request &req, typename Service::Response &resp)
      {
        try
        {
          handle(node, req, resp);
        }
        catch (const std::exception &e)
        {
          std::fprintf(stderr, "[lwrcl] parameter service of %s failed: %s\n", node.get_fully_qualified_name(), e.what());
        }
      }

#ifdef LWRCL_NATIVE_IPC
      template <class Service>
      void serve_encoded(Node &node, const std::vector<uint8_t> &in, std::vector<uint8_t> &out)
      {
        typename Service::Request request;
        Serialization<typename Service::Request>::deserialize_from_buffer(in.data(), in.size(), &request);
        typename Service::Response response;
        serve<Service>(node, request, response);
        out = Serialization<typename Service::Response>::serialize_to_vector(response);
      }
      inline void serve_native(Node &node, const parameter_wire::NativeParameterCall_Request &call,
                               parameter_wire::NativeParameterCall_Response &reply)
      {
        try
        {
          switch (call.kind)
          {
          case parameter_wire::kDescribeParameters: serve_encoded<parameter_wire::DescribeParameters>(node, call.payload, reply.payload); break;
          case parameter_wire::kGetParameterTypes: serve_encoded<parameter_wire::GetParameterTypes>(node, call.payload, reply.payload); break;
          case parameter_wire::kGetParameters: serve_encoded<parameter_wire::GetParameters>(node, call.payload, reply.payload); break;
          case parameter_wire::kListParameters: serve_encoded<parameter_wire::ListParameters>(node, call.payload, reply.payload); break;
          case parameter_wire::kSetParameters: serve_encoded<parameter_wire::SetParameters>(node, call.payload, reply.payload); break;
          case parameter_wire::kSetParametersAtomically: serve_encoded<parameter_wire::SetParametersAtomically>(node, call.payload, reply.payload); break;
          default: break;
          }
        }
        catch (const std::exception &e)
        {
          std::fprintf(stderr, "[lwrcl] parameter request to %s failed: %s\n", node.get_fully_qualified_name(), e.what());
        }
      }
#else
      // One worker thread for the parameter requests of all nodes of the process (started on the
      // first request, never stopped: it only waits on a condition variable when idle).
      class RequestWorker
      {
      public:
        static RequestWorker &instance()
        {
          static RequestWorker *worker = new RequestWorker(); // intentionally leaked (detached thread)
          return *worker;
        }
        void post(std::function<void()> job)
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (!started_)
          {
            started_ = true;
            std::thread([this]() { run(); }).detach();
          }
          jobs_.push_back(std::move(job));
          cv_.notify_one();
        }

      private:
        void run()
        {
          for (;;)
          {
            std::function<void()> job;
            {
              std::unique_lock<std::mutex> lock(mutex_);
              cv_.wait(lock, [this]() { return !jobs_.empty(); });
              job = std::move(jobs_.front());
              jobs_.pop_front();
            }
            try
            {
              job();
            }
            catch (...)
            {
            }
          }
        }
        std::mutex mutex_;
        std::condition_variable cv_;
        std::deque<std::function<void()>> jobs_;
        bool started_ = false;
      };

      // The node as the requests see it; shutdown() clears it (waiting for a request in progress).
      struct ServedNode
      {
        std::mutex mutex;
        Node *node = nullptr;
        std::shared_ptr<std::mutex> callback_mutex;
      };

      // A parameter service on rmw_zenoh_cpp's key expressions (as lwrcl::Service, without its thread).
      template <class Service>
      void declare_zenoh_service(const std::shared_ptr<ZenohParticipant> &participant, uint32_t node_id,
                                 const std::string &ns, const std::string &node_name, const std::string &service_name,
                                 const std::shared_ptr<ServedNode> &served, std::vector<std::optional<zenoh::Queryable<void>>> &queryables,
                                 std::vector<std::optional<zenoh::LivelinessToken>> &tokens)
      {
        using Request = typename Service::Request;
        using Response = typename Service::Response;
        const std::string dds_type = zenoh_compat::get_dds_service_type_name<Request>();
        const std::string type_hash = zenoh_compat::get_service_type_hash<Request, Response>();
        const size_t domain_id = participant->domain_id();
        zenoh::Session::QueryableOptions options;
        options.complete = true; // as rmw_zenoh_cpp (its clients query ALL_COMPLETE)
        queryables.emplace_back(participant->session().declare_queryable(
            zenoh::KeyExpr(zenoh_compat::make_topic_sub_keyexpr(domain_id, service_name, dds_type)),
            [served](const zenoh::Query &query) {
              auto held = std::make_shared<zenoh::Query>(query.clone());
              RequestWorker::instance().post([served, held]() {
                std::lock_guard<std::mutex> node_lock(served->mutex);
                if (!served->node) return;
                auto payload = held->get_payload();
                if (!payload) return;
                const std::vector<uint8_t> bytes = payload->get().as_vector();
                Request request;
                Serialization<Request>::deserialize_from_buffer(bytes.data(), bytes.size(), &request);
                Response response;
                {
                  std::unique_lock<std::mutex> callback_lock;
                  if (served->callback_mutex) callback_lock = std::unique_lock<std::mutex>(*served->callback_mutex);
                  serve<Service>(*served->node, request, response);
                }
                zenoh::Query::ReplyOptions reply_options;
                if (auto attachment = held->get_attachment())
                {
                  zenoh_compat::AttachmentData in(attachment->get());
                  zenoh_compat::AttachmentData out(in.sequence_number(), zenoh_compat::now_ns(), in.source_gid());
                  reply_options.attachment = out.serialize_to_zbytes();
                }
                held->reply(held->get_keyexpr(), zenoh::Bytes(Serialization<Response>::serialize_to_vector(response)),
                            std::move(reply_options));
              });
            },
            zenoh::closures::none, std::move(options)));
        tokens.emplace_back(participant->session().liveliness_declare_token(zenoh::KeyExpr(zenoh_compat::make_liveliness_keyexpr(
            domain_id, participant->zid_str(), node_id, participant->next_entity_id(), "SS", ns, node_name, service_name,
            dds_type, type_hash, zenoh_compat::qos_to_keyexpr(ParametersQoS())))));
      }

      struct ZenohServices
      {
        std::shared_ptr<ServedNode> served = std::make_shared<ServedNode>();
        std::vector<std::optional<zenoh::Queryable<void>>> queryables;
        std::vector<std::optional<zenoh::LivelinessToken>> tokens;
        ~ZenohServices()
        {
          for (auto &t : tokens) zenoh_compat::release(t);
          for (auto &q : queryables) zenoh_compat::release(q);
          std::lock_guard<std::mutex> lock(served->mutex); // waits for a request in progress
          served->node = nullptr;
        }
      };
#endif
    } // namespace parameter_runtime
  } // namespace detail

  struct Node::ParameterInfra
  {
    NodeParameters argument_overrides; // from NodeOptions::arguments(), keyed like node_parameters
    bool events = false;               // start_parameter_event_publisher
    std::mutex event_mutex;            // creates the publisher (Native: lazily) and orders events
    std::shared_ptr<Publisher<parameter_wire::ParameterEvent>> event_publisher;
    std::shared_ptr<void> services;
  };

  void Node::init_parameter_overrides()
  {
    auto infra = std::make_shared<ParameterInfra>();
    if (!node_options_.arguments().empty()) parse_parameter_arguments(node_options_.arguments(), infra->argument_overrides);
    std::atomic_store(&parameter_infra_, infra);
  }

  bool Node::find_node_parameter_override(const std::string &name, Parameter &out) const
  {
    for (const auto &param : node_options_.parameter_overrides())
    {
      if (param.get_name() == name)
      {
        out = param;
        return true;
      }
    }
    if (auto infra = std::atomic_load(&parameter_infra_))
    {
      for (const std::string &key : {fully_qualified_name_, name_, std::string("/**")})
      {
        auto node_it = infra->argument_overrides.find(key);
        if (node_it == infra->argument_overrides.end()) continue;
        auto it = node_it->second.find(name);
        if (it == node_it->second.end()) continue;
        out = it->second;
        return true;
      }
    }
    return node_options_.use_global_arguments() && find_parameter_override({}, fully_qualified_name_, name_, name, out);
  }

  rcl_interfaces::msg::ListParametersResult Node::list_parameters(
      const std::vector<std::string> &prefixes, uint64_t depth) const
  {
    const char separator = '.';
    std::vector<std::string> names;
    {
      std::lock_guard<std::mutex> lock(parameters_mutex_);
      names.reserve(parameters_.size());
      for (const auto &kv : parameters_) names.push_back(kv.first);
    }
    std::sort(names.begin(), names.end()); // rclcpp keeps parameters in a std::map
    auto levels = [&](const std::string &s) { return static_cast<uint64_t>(std::count(s.begin(), s.end(), separator)); };
    rcl_interfaces::msg::ListParametersResult result;
    for (const auto &name : names)
    {
      const bool get_all = prefixes.empty() && (depth == 0 || levels(name) < depth);
      bool prefix_matches = false;
      for (const auto &prefix : prefixes)
      {
        if (name == prefix) prefix_matches = true;
        else if (name.compare(0, prefix.size() + 1, prefix + separator) == 0)
          prefix_matches = depth == 0 || levels(name.substr(prefix.size() + 1)) < depth;
        if (prefix_matches) break;
      }
      if (!get_all && !prefix_matches) continue;
      result.names.push_back(name);
      const auto last = name.find_last_of(separator);
      if (last != std::string::npos)
      {
        const std::string prefix = name.substr(0, last);
        if (std::find(result.prefixes.begin(), result.prefixes.end(), prefix) == result.prefixes.end())
          result.prefixes.push_back(prefix);
      }
    }
    return result;
  }

  std::vector<rcl_interfaces::msg::ParameterDescriptor> Node::describe_parameters(const std::vector<std::string> &names) const
  {
    std::vector<rcl_interfaces::msg::ParameterDescriptor> result;
    result.reserve(names.size());
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    for (const auto &name : names)
    {
      rcl_interfaces::msg::ParameterDescriptor d;
      d.name = name;
      auto it = parameters_.find(name);
      if (it == parameters_.end())
      {
        if (!node_options_.allow_undeclared_parameters()) throw exceptions::ParameterNotDeclaredException(name);
        result.push_back(d);
        continue;
      }
      d.type = static_cast<uint8_t>(it->second.get_type());
      auto c = parameter_constraints_.find(name);
      if (c != parameter_constraints_.end())
      {
        const auto &k = c->second;
        if (d.type == PARAMETER_NOT_SET) d.type = static_cast<uint8_t>(k.declared_type);
        d.description = k.description;
        d.additional_constraints = k.additional_constraints;
        d.read_only = k.read_only;
        d.dynamic_typing = k.dynamic_typing;
        if (k.has_double_range)
        {
          rcl_interfaces::msg::FloatingPointRange r;
          r.from_value = k.double_from;
          r.to_value = k.double_to;
          r.step = k.double_step;
          d.floating_point_range.push_back(r);
        }
        if (k.has_integer_range)
        {
          rcl_interfaces::msg::IntegerRange r;
          r.from_value = k.integer_from;
          r.to_value = k.integer_to;
          r.step = k.integer_step;
          d.integer_range.push_back(r);
        }
      }
      result.push_back(std::move(d));
    }
    return result;
  }

  std::vector<uint8_t> Node::get_parameter_types(const std::vector<std::string> &names) const
  {
    std::vector<uint8_t> result;
    result.reserve(names.size());
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    for (const auto &name : names)
    {
      auto it = parameters_.find(name);
      if (it != parameters_.end()) result.push_back(static_cast<uint8_t>(it->second.get_type()));
      else if (node_options_.allow_undeclared_parameters()) result.push_back(PARAMETER_NOT_SET);
      else throw exceptions::ParameterNotDeclaredException(name);
    }
    return result;
  }

  void Node::publish_parameter_event(const std::vector<Parameter> &new_parameters,
                                     const std::vector<Parameter> &changed_parameters,
                                     const std::vector<Parameter> &deleted_parameters)
  {
    if (new_parameters.empty() && changed_parameters.empty() && deleted_parameters.empty()) return;
    auto infra = std::atomic_load(&parameter_infra_);
    if (!infra || !infra->events) return;
    parameter_wire::ParameterEvent event;
    const int64_t ns = now().nanoseconds();
    event.stamp.sec = static_cast<int32_t>(ns / 1000000000LL);
    event.stamp.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
    event.node = fully_qualified_name_;
    for (const auto &p : new_parameters) event.new_parameters.push_back(detail::parameter_runtime::to_wire(p));
    for (const auto &p : changed_parameters) event.changed_parameters.push_back(detail::parameter_runtime::to_wire(p));
    for (const auto &p : deleted_parameters) event.deleted_parameters.push_back(detail::parameter_runtime::to_wire(p));
    try
    {
      std::lock_guard<std::mutex> lock(infra->event_mutex);
      if (!infra->event_publisher)
      {
        infra->event_publisher =
            create_publisher<parameter_wire::ParameterEvent>("/parameter_events", node_options_.parameter_event_qos());
      }
      infra->event_publisher->publish(event);
    }
    catch (const std::exception &e)
    {
      std::fprintf(stderr, "[lwrcl] %s: publishing /parameter_events failed: %s\n", fully_qualified_name_.c_str(), e.what());
    }
  }

  ParameterValue Node::declare_parameter(const std::string &name, ParameterType type,
                                        const rcl_interfaces::msg::ParameterDescriptor &parameter_descriptor,
                                        bool ignore_override)
  {
    if (type == PARAMETER_NOT_SET)
    {
      throw std::invalid_argument("declare_parameter(): the provided parameter type cannot be rclcpp::PARAMETER_NOT_SET");
    }
    auto constraints = detail::constraints_from(parameter_descriptor);
    constraints.declared_type = type;
    Parameter initial(name);
    if (!ignore_override && find_node_parameter_override(name, initial) && !constraints.dynamic_typing &&
        initial.get_type() != PARAMETER_NOT_SET && initial.get_type() != type)
    {
      // As the other declare_parameter overloads, an integer override reads as a double.
      if (type == PARAMETER_DOUBLE && initial.get_type() == PARAMETER_INTEGER)
      {
        initial = Parameter(name, static_cast<double>(initial.as_int()));
      }
      else
      {
        throw exceptions::InvalidParameterTypeException(
            name, "Wrong parameter type, parameter {" + name + "} is of type {" + to_string(type) +
                      "}, setting it to {" + to_string(initial.get_type()) + "} is not allowed.");
      }
    }
    return declare_parameter_impl(name, Parameter(name, initial.get_parameter_value()), constraints, true, false)
        .get_parameter_value();
  }

  // Every override for this node, by parameter name: the global parameter files and "-p" arguments
  // (if NodeOptions::use_global_arguments()), then NodeOptions::arguments(), then
  // NodeOptions::parameter_overrides(); within each source "/**", the node name, then the fully
  // qualified name. Later entries win.
  std::map<std::string, Parameter> Node::collect_parameter_overrides() const
  {
    std::map<std::string, Parameter> overrides;
    auto take = [&](const NodeParameters &source) {
      for (const std::string &key : {std::string("/**"), name_, fully_qualified_name_})
      {
        auto it = source.find(key);
        if (it == source.end()) continue;
        for (const auto &kv : it->second) overrides[kv.first] = kv.second;
      }
    };
    if (node_options_.use_global_arguments())
    {
      std::lock_guard<std::mutex> lock(node_parameters_mutex);
      take(node_parameters);
    }
    if (auto infra = std::atomic_load(&parameter_infra_)) take(infra->argument_overrides);
    for (const auto &p : node_options_.parameter_overrides()) overrides[p.get_name()] = p;
    return overrides;
  }

  void Node::start_parameter_infrastructure()
  {
    auto infra = std::atomic_load(&parameter_infra_);
    if (!infra) return;
    parameter_wire::register_type_hashes();
    if (node_options_.start_parameter_event_publisher())
    {
      infra->events = true;
#ifndef LWRCL_NATIVE_IPC
      // Zenoh: at once, as rclcpp (the graph shows it; a Zenoh publisher costs nothing until used).
      infra->event_publisher =
          create_publisher<parameter_wire::ParameterEvent>("/parameter_events", node_options_.parameter_event_qos());
#endif
    }
    // As rclcpp: every override for this node becomes a declared parameter.
    if (node_options_.automatically_declare_parameters_from_overrides())
    {
      for (const auto &kv : collect_parameter_overrides())
      {
        if (has_parameter(kv.first) || kv.second.get_type() == PARAMETER_NOT_SET) continue;
        declare_parameter_impl(kv.first, kv.second, detail::ParameterConstraints(), true, false);
      }
    }
    if (!node_options_.start_parameter_services()) return;
    const std::string base = fully_qualified_name_ == "/" ? std::string() : fully_qualified_name_;
#ifdef LWRCL_NATIVE_IPC
    try
    {
      infra->services = std::static_pointer_cast<void>(transport_->create_service<parameter_wire::NativeParameterCall>(
          base + parameter_wire::native_parameter_service_suffix(),
          [this](std::shared_ptr<parameter_wire::NativeParameterCall_Request> call,
                 std::shared_ptr<parameter_wire::NativeParameterCall_Response> reply) {
            detail::parameter_runtime::serve_native(*this, *call, *reply);
          }));
    }
    catch (const std::exception &e)
    {
      std::fprintf(stderr, "[lwrcl] %s: parameter services unavailable: %s\n", fully_qualified_name_.c_str(), e.what());
    }
#else
    auto services = std::make_shared<detail::parameter_runtime::ZenohServices>();
    services->served->node = this;
    services->served->callback_mutex = callback_mutex_;
    auto add = [&](auto tag, const char *suffix) {
      using Service = typename decltype(tag)::type;
      detail::parameter_runtime::declare_zenoh_service<Service>(participant_, node_id_, namespace_, name_, base + suffix,
                                                                services->served, services->queryables, services->tokens);
    };
    try
    {
      add(detail::parameter_runtime::type_tag<parameter_wire::DescribeParameters>{}, "/describe_parameters");
      add(detail::parameter_runtime::type_tag<parameter_wire::GetParameterTypes>{}, "/get_parameter_types");
      add(detail::parameter_runtime::type_tag<parameter_wire::GetParameters>{}, "/get_parameters");
      add(detail::parameter_runtime::type_tag<parameter_wire::ListParameters>{}, "/list_parameters");
      add(detail::parameter_runtime::type_tag<parameter_wire::SetParameters>{}, "/set_parameters");
      add(detail::parameter_runtime::type_tag<parameter_wire::SetParametersAtomically>{}, "/set_parameters_atomically");
    }
    catch (const std::exception &e)
    {
      std::fprintf(stderr, "[lwrcl] %s: parameter services unavailable: %s\n", fully_qualified_name_.c_str(), e.what());
    }
    infra->services = std::move(services);
#endif
  }

  void Node::stop_parameter_infrastructure()
  {
    // Services first (waits for a request in progress), then the event publisher.
    if (auto infra = std::atomic_exchange(&parameter_infra_, std::shared_ptr<ParameterInfra>()))
    {
      infra->services.reset();
      infra->event_publisher.reset();
    }
  }
