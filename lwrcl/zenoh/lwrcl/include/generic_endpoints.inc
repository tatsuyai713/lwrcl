    // Included in the public section of lwrcl::Node (Zenoh).
    // rclcpp::Node::create_generic_publisher / create_generic_subscription: the topic type is a
    // name ("pkg/msg/Name") and samples are rclcpp::SerializedMessage holding CDR, keyed and
    // announced as rmw_zenoh_cpp does (see zenoh_generic.hpp for the type hash).
    template <typename... Options>
    std::shared_ptr<Publisher<SerializedMessage>> create_generic_publisher(
        const std::string &topic_name, const std::string &topic_type, const QoS &qos, Options &&...)
    {
      const std::string resolved = resolve_topic_name(topic_name);
      const auto type = zenoh_compat::generic_topic_type(
          participant_->session(), participant_->domain_id(), resolved, topic_type);
      auto publisher = std::make_shared<Publisher<SerializedMessage>>(
          participant_, resolved, qos, node_id_, namespace_, name_, &type);
      register_generic_endpoint(true, resolved, topic_type, publisher);
      std::lock_guard<decltype(entity_list_mutex_)> lock(entity_list_mutex_);
      publisher_list_.push_front(publisher);
      return publisher;
    }

    template <typename CallbackT, typename... Options>
    std::shared_ptr<Subscription<SerializedMessage>> create_generic_subscription(
        const std::string &topic_name, const std::string &topic_type, const QoS &qos,
        CallbackT &&callback, Options &&...options)
    {
      const std::string resolved = resolve_topic_name(topic_name);
      // Subscribers match every hash, so no graph query is needed for theirs.
      zenoh_compat::TopicType type;
      type.dds_name = zenoh_compat::generic_dds_type_name(topic_type);
      if (!zenoh_compat::type_hash_detail::find_registered(type.dds_name, type.hash))
      {
        type.hash = zenoh_compat::installed_type_hash(topic_type);
        if (type.hash.empty()) type.hash = zenoh_compat::unknown_type_hash();
      }
      auto group = this->lwrcl_entity_group(::lwrcl::detail::group_of(options...));
      auto subscription = std::make_shared<Subscription<SerializedMessage>>(
          participant_, resolved, qos,
          ::lwrcl::detail::make_subscription_callback<SerializedMessage>(std::forward<CallbackT>(callback)),
          callback_mutex_, node_id_, namespace_, name_, &type);
      subscription->lwrcl_set_callback_group(group, group ? group->lwrcl_callback_mutex() : callback_mutex_);
      subscription->attach_to_node(node_cv_, node_cv_mutex_, node_data_pending_);
      register_generic_endpoint(false, resolved, topic_type, subscription);
      {
        std::lock_guard<decltype(entity_list_mutex_)> lock(entity_list_mutex_);
        subscription_list_.push_front(subscription);
        entity_generation_.fetch_add(1, std::memory_order_acq_rel);
      }
      notify_spin_wakeup();
      return subscription;
    }

  private:
    template <typename Endpoint>
    void register_generic_endpoint(bool is_publisher, const std::string &topic, const std::string &topic_type,
                                   const std::shared_ptr<Endpoint> &endpoint)
    {
      core::LocalGraph::Endpoint e;
      e.kind = is_publisher ? core::EndpointKind::Publisher : core::EndpointKind::Subscription;
      e.node = std::string(get_fully_qualified_name());
      e.topic = topic;
      e.type = topic_type;
      for (size_t pos = e.type.find("::"); pos != std::string::npos; pos = e.type.find("::"))
      {
        e.type.replace(pos, 2, "/");
      }
      e.alive = std::static_pointer_cast<const void>(endpoint);
      if constexpr (std::is_convertible<std::shared_ptr<Endpoint>, std::shared_ptr<IPublisher>>::value)
      {
        e.publisher = std::static_pointer_cast<IPublisher>(endpoint);
      }
      core::LocalGraph::instance().add_endpoint(std::move(e));
    }

  public:
