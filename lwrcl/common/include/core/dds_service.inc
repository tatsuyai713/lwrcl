  template <typename T>
  class Service : public IService, public std::enable_shared_from_this<Service<T>>
  {
    using Rpc = core::DdsRpc<Subscription<typename T::Request>>;
    using Identity = typename Rpc::Identity;

    Service() = default;

  public:
    using SharedPtr = std::shared_ptr<Service>;
    using SharedRequest = std::shared_ptr<typename T::Request>;
    using SharedResponse = std::shared_ptr<typename T::Response>;

    using HeaderCallback = std::function<void(std::shared_ptr<rmw_request_id_t>, SharedRequest, SharedResponse)>;

    template <class Participant, class Callback>
    static SharedPtr create(Participant participant, const std::string &service_name, Callback callback,
            std::shared_ptr<std::mutex> node_mutex)
    {
      // Publish the shared owner before starting the subscription worker.
      SharedPtr self(new Service);
      self->set_callback(std::move(callback));
      self->init_entities(participant, service_name, std::move(node_mutex));
      return self;
    }

    template <class Participant, class Callback>
    Service(Participant participant, const std::string &service_name, Callback callback,
            std::shared_ptr<std::mutex> node_mutex)
    {
      set_callback(std::move(callback));
      init_entities(participant, service_name, std::move(node_mutex));
    }

    ~Service() override { stop(); }

    Service(const Service &) = delete;
    Service &operator=(const Service &) = delete;
    Service(Service &&) = delete;
    Service &operator=(Service &&) = delete;

    void stop() override
    {
      if (stopped_.exchange(true, std::memory_order_acq_rel)) return;
      std::shared_ptr<Subscription<typename T::Request>> sub;
      std::shared_ptr<Publisher<typename T::Response>> pub;
      {
        std::lock_guard<std::mutex> lock(entity_mutex_);
        sub = std::move(subscription_);
        pub = std::move(publisher_);
        pending_.clear();
      }
      if (sub) sub->stop();
    }

    void send_response(const rmw_request_id_t &header, const typename T::Response &response)
    {
      std::lock_guard<std::mutex> lock(entity_mutex_);
      auto it = pending_.find(Rpc::identity(header));
      if (!publisher_ || it == pending_.end() || it->second)
        throw std::runtime_error("Unknown or completed service request");
      if constexpr (Rpc::correlated)
      {
        Rpc::reply(*publisher_, response, it->first);
        pending_.erase(it);
      }
      else
      {
        // Without a wire identity, an out-of-order reply would complete the wrong future.
        it->second = std::make_shared<typename T::Response>(response);
        while (!pending_.empty() && pending_.begin()->second)
        {
          publisher_->publish(pending_.begin()->second);
          pending_.erase(pending_.begin());
        }
      }
    }

  private:
    using Immediate = std::function<void(SharedRequest, SharedResponse)>;
    using Deferred = std::function<void(std::shared_ptr<rmw_request_id_t>, SharedRequest)>;

    void set_callback(Immediate callback) { callback_function_ = std::move(callback); }

    void set_callback(HeaderCallback callback) { header_callback_ = std::move(callback); }

    void set_callback(Deferred callback)
    {
      deferred_ = std::move(callback);
    }

    void dispatch_deferred(SharedRequest request, const Identity &id)
    {
      auto header = std::make_shared<rmw_request_id_t>(Rpc::header(id));
      {
        std::lock_guard<std::mutex> lock(entity_mutex_);
        if (!publisher_ || !pending_.emplace(id, nullptr).second) return;
      }
      try
      {
        deferred_(header, std::move(request));
      }
      catch (...)
      {
        if constexpr (Rpc::correlated)
        {
          std::lock_guard<std::mutex> lock(entity_mutex_);
          pending_.erase(id);
        }
        throw;
      }
    }

    template <class Participant>
    void init_entities(Participant participant, const std::string &name, std::shared_ptr<std::mutex> node_mutex)
    {
      RMWQoSProfile rmw_qos_profile_services = rmw_qos_profile_services_default;
      QoS service_qos(KeepLast(10), rmw_qos_profile_services);

      publisher_ = std::make_shared<Publisher<typename T::Response>>(
          participant, "rp/" + name + "_Response", service_qos);

      const auto owner = this->weak_from_this();
      auto req_cb = Rpc::on_request([this, owner, managed = !owner.expired()](SharedRequest request, const Identity &id) {
        // A callback may shut down its node and release the last service handle.
        const auto keep_alive = owner.lock();
        if (managed && !keep_alive) return;
        if (stopped_.load(std::memory_order_acquire)) return;
        if (deferred_) return dispatch_deferred(std::move(request), id);
        if (!callback_function_ && !header_callback_) return;
        auto response = std::make_shared<typename T::Response>();
        if (header_callback_)
          header_callback_(std::make_shared<rmw_request_id_t>(Rpc::header(id)), request, response);
        else
          callback_function_(request, response);
        std::shared_ptr<Publisher<typename T::Response>> pub;
        {
          std::lock_guard<std::mutex> lock(entity_mutex_);
          pub = publisher_;
        }
        if (!stopped_.load(std::memory_order_acquire) && pub) Rpc::reply(*pub, *response, id);
      });

      auto mutex_to_use = node_mutex ? std::move(node_mutex) : std::make_shared<std::mutex>();
      subscription_ = std::make_shared<Subscription<typename T::Request>>(
          participant, "rp/" + name + "_Request", service_qos,
          std::move(req_cb), std::move(mutex_to_use));
    }

    Immediate callback_function_;
    Deferred deferred_;
    HeaderCallback header_callback_;
    std::map<Identity, SharedResponse> pending_;
    std::mutex entity_mutex_;
    std::shared_ptr<Publisher<typename T::Response>> publisher_;
    std::shared_ptr<Subscription<typename T::Request>> subscription_;
    std::atomic<bool> stopped_{false};
  };
