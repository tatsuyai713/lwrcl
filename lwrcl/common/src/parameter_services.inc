  struct Node::ParameterInfra
  {
    NodeParameters argument_overrides; // from NodeOptions::arguments(), keyed like node_parameters
    bool events = false;               // start_parameter_event_publisher
    std::mutex event_mutex;            // creates the publisher (Native: lazily) and orders events
    std::shared_ptr<Publisher<rcl_interfaces::msg::ParameterEvent>> event_publisher;
    std::shared_ptr<void> services;
  };

  // ---------------------------------------------------------------------------------------------
  // Per-node parameter services and /parameter_events.
  // DDS and SOME/IP use the public service API and opt in through NodeOptions.
  // Cost per node (start_parameter_services / start_parameter_event_publisher):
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

      template <class Add>
      void for_each_service(Add add)
      {
        add(type_tag<parameter_wire::DescribeParameters>{});
        add(type_tag<parameter_wire::GetParameterTypes>{});
        add(type_tag<parameter_wire::GetParameters>{});
        add(type_tag<parameter_wire::ListParameters>{});
        add(type_tag<parameter_wire::SetParameters>{});
        add(type_tag<parameter_wire::SetParametersAtomically>{});
      }

      inline rcl_interfaces::msg::ParameterValue to_msg_value(const Parameter &p)
      {
        return parameter_msg::value_from_parameter<rcl_interfaces::msg::ParameterValue>(p);
      }
      inline rcl_interfaces::msg::Parameter to_msg(const Parameter &p)
      {
        return parameter_msg::parameter_to_msg<rcl_interfaces::msg::Parameter>(p);
      }
      inline Parameter from_msg(const std::string &name, const rcl_interfaces::msg::ParameterValue &v)
      {
        return parameter_msg::parameter_from_value(name, v);
      }

      // The six services, as rclcpp's ParameterService (Jazzy): undeclared names give an empty
      // response (get/get_types/describe) or an unsuccessful result whose reason is the exception text.
      inline void handle(Node &node, const rcl_interfaces::srv::ListParameters_Request &req,
                         rcl_interfaces::srv::ListParameters_Response &resp)
      {
        auto r = node.list_parameters(req.prefixes, req.depth);
        resp.result.names = std::move(r.names);
        resp.result.prefixes = std::move(r.prefixes);
      }
      inline void handle(Node &node, const rcl_interfaces::srv::GetParameters_Request &req,
                         rcl_interfaces::srv::GetParameters_Response &resp)
      {
        try
        {
          for (const auto &p : node.get_parameters(req.names)) resp.values.push_back(to_msg_value(p));
        }
        catch (const exceptions::ParameterNotDeclaredException &)
        {
          resp.values.clear();
        }
      }
      inline void handle(Node &node, const rcl_interfaces::srv::GetParameterTypes_Request &req,
                         rcl_interfaces::srv::GetParameterTypes_Response &resp)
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
      inline rcl_interfaces::msg::SetParametersResult set_one(Node &node, const std::vector<Parameter> &parameters)
      {
        try
        {
          return node.set_parameters_atomically(parameters);
        }
        catch (const std::exception &e)
        {
          rcl_interfaces::msg::SetParametersResult r;
          r.successful = false;
          r.reason = e.what();
          return r;
        }
      }
      inline void handle(Node &node, const rcl_interfaces::srv::SetParameters_Request &req,
                         rcl_interfaces::srv::SetParameters_Response &resp)
      {
        for (const auto &p : req.parameters) resp.results.push_back(set_one(node, {from_msg(p.name, p.value)}));
      }
      inline void handle(Node &node, const rcl_interfaces::srv::SetParametersAtomically_Request &req,
                         rcl_interfaces::srv::SetParametersAtomically_Response &resp)
      {
        std::vector<Parameter> parameters;
        for (const auto &p : req.parameters) parameters.push_back(from_msg(p.name, p.value));
        resp.result = set_one(node, parameters);
      }
      inline void handle(Node &node, const rcl_interfaces::srv::DescribeParameters_Request &req,
                         rcl_interfaces::srv::DescribeParameters_Response &resp)
      {
        try
        {
          for (const auto &d : node.describe_parameters(req.names)) resp.descriptors.push_back(d);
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
#elif defined(LWRCL_ZENOH_TYPE_HASH_HPP_)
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

  void Node::publish_parameter_event(const std::vector<Parameter> &new_parameters,
                                     const std::vector<Parameter> &changed_parameters,
                                     const std::vector<Parameter> &deleted_parameters)
  {
    if (new_parameters.empty() && changed_parameters.empty() && deleted_parameters.empty()) return;
    auto infra = std::atomic_load(&parameter_infra_);
    if (!infra || !infra->events) return;
    rcl_interfaces::msg::ParameterEvent event;
    const int64_t ns = now().nanoseconds();
    event.stamp.sec = static_cast<int32_t>(ns / 1000000000LL);
    event.stamp.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
    event.node = fully_qualified_name_;
    for (const auto &p : new_parameters) event.new_parameters.push_back(detail::parameter_runtime::to_msg(p));
    for (const auto &p : changed_parameters) event.changed_parameters.push_back(detail::parameter_runtime::to_msg(p));
    for (const auto &p : deleted_parameters) event.deleted_parameters.push_back(detail::parameter_runtime::to_msg(p));
    try
    {
      std::lock_guard<std::mutex> lock(infra->event_mutex);
      if (!infra->event_publisher)
      {
        infra->event_publisher =
            create_publisher<rcl_interfaces::msg::ParameterEvent>("/parameter_events", node_options_.parameter_event_qos());
      }
      infra->event_publisher->publish(event);
    }
    catch (const std::exception &e)
    {
      std::fprintf(stderr, "[lwrcl] %s: publishing /parameter_events failed: %s\n", fully_qualified_name_.c_str(), e.what());
    }
  }

  void Node::start_parameter_infrastructure()
  {
    auto infra = std::atomic_load(&parameter_infra_);
    if (!infra)
    {
      declare_parameter_overrides();
      return;
    }
    if (node_options_.start_parameter_event_publisher())
    {
      infra->events = true;
#if !defined(LWRCL_NATIVE_IPC) && !defined(LWRCL_MIDDLEWARE_NODE)
      // Zenoh: at once, as rclcpp (the graph shows it; a Zenoh publisher costs nothing until used).
      // A node on a Native IPC graph creates it when it first publishes, as Native does.
      if (participant_)
        infra->event_publisher =
            create_publisher<rcl_interfaces::msg::ParameterEvent>("/parameter_events", node_options_.parameter_event_qos());
#endif
    }
    declare_parameter_overrides();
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
#elif defined(LWRCL_MIDDLEWARE_NODE)
    // Node::create_service keeps each service alive until Node::shutdown.
    auto add = [this, &base](auto tag) {
      using Method = typename decltype(tag)::type;
      create_service<Method>(base + "/" + parameter_wire::service_kind<Method>::name,
          [this](std::shared_ptr<typename Method::Request> req, std::shared_ptr<typename Method::Response> res) {
            detail::parameter_runtime::serve<Method>(*this, *req, *res);
          });
    };
    detail::parameter_runtime::for_each_service(add);
#else
    if (!participant_) return;  // a node on a Native IPC graph: no parameter services
    auto services = std::make_shared<detail::parameter_runtime::ZenohServices>();
    services->served->node = this;
    services->served->callback_mutex = callback_mutex_;
    auto add = [&](auto tag) {
      using Service = typename decltype(tag)::type;
      const auto path = base + "/" + parameter_wire::service_kind<Service>::name;
      detail::parameter_runtime::declare_zenoh_service<Service>(
          participant_, node_id_, namespace_, name_, path, services->served, services->queryables, services->tokens);
    };
    try
    {
      detail::parameter_runtime::for_each_service(add);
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
