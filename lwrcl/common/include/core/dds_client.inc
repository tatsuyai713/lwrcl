  template <typename T>
  class Client : public IClient, public std::enable_shared_from_this<Client<T>>
  {
    using Rpc = core::DdsRpc<Subscription<typename T::Response>>;
    using Identity = typename Rpc::Identity;

    Client() = default;

  public:
    using SharedPtr = std::shared_ptr<Client>;
    using SharedRequest = std::shared_ptr<typename T::Request>;
    using SharedResponse = std::shared_ptr<typename T::Response>;
    using SharedFuture = std::shared_future<SharedResponse>;
    using PendingResponse = core::ResponsePromise<SharedResponse>;

    template <class Participant>
    static SharedPtr create(Participant participant, const std::string &service_name,
            std::shared_ptr<std::mutex> node_mutex)
    {
      // Publish the shared owner before starting the subscription worker.
      SharedPtr self(new Client);
      self->init_entities(participant, service_name, std::move(node_mutex));
      return self;
    }

    template <class Participant>
    Client(Participant participant, const std::string &service_name,
            std::shared_ptr<std::mutex> node_mutex)
    {
      init_entities(participant, service_name, std::move(node_mutex));
    }

    ~Client() override { stop(); }

    Client(const Client &) = delete;
    Client &operator=(const Client &) = delete;
    Client(Client &&) = delete;
    Client &operator=(Client &&) = delete;

    using Pending = std::shared_ptr<PendingResponse>;
    using Requests = std::conditional_t<Rpc::correlated, std::map<Identity, Pending>, std::deque<Pending>>;

    void handle_response(SharedResponse response, const Identity &id = {})
    {
      if (stopped_.load(std::memory_order_acquire)) return;
      std::shared_ptr<PendingResponse> promise;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if constexpr (Rpc::correlated)
        {
          // Replies for other clients, duplicates and late replies have no entry.
          auto it = response_promises_.find(id);
          if (it == response_promises_.end()) return;
          promise = std::move(it->second);
          response_promises_.erase(it);
        }
        else if (!response_promises_.empty())
        {
          promise = std::move(response_promises_.front());
          response_promises_.pop_front();
        }
      }
      if (promise) promise->set_value(std::move(response));
    }

    void stop() override
    {
      if (stopped_.exchange(true, std::memory_order_acq_rel)) return;
      std::shared_ptr<Subscription<typename T::Response>> sub;
      std::shared_ptr<Publisher<typename T::Request>> pub;
      Requests pending;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        sub = std::move(subscription_);
        pub = std::move(publisher_);
        pending.swap(response_promises_);
      }
      if (sub) sub->stop();
      for (auto &entry : pending)
      {
        try
        {
          auto error = std::make_exception_ptr(std::runtime_error("Client stopped before response received"));
          if constexpr (Rpc::correlated) entry.second->set_exception(error);
          else entry->set_exception(error);
        }
        catch (...) {}
      }
    }

    // Correlation allows late replies to be discarded safely after pruning.
    // Destroy promises outside mutex_: a callback capture can own user objects.
    template<class Mode = Rpc, std::enable_if_t<Mode::correlated, int> = 0>
    size_t prune_pending_requests()
    {
      Requests abandoned;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        abandoned.swap(response_promises_);
      }
      return abandoned.size();
    }

    SharedFuture async_send_request(SharedRequest request, std::function<void(SharedFuture)> callback = {})
    {
      auto promise = std::make_shared<PendingResponse>(std::move(callback));
      auto future = promise->future();

      if (!request)
      {
        promise->set_exception(std::make_exception_ptr(std::invalid_argument("Request pointer is null")));
        return future;
      }

      // Hold the lock through publication so a fast reply cannot race registration.
      std::unique_lock<std::mutex> lock(mutex_);
      if (stopped_.load(std::memory_order_acquire) || !publisher_)
      {
        lock.unlock();
        promise->set_exception(std::make_exception_ptr(std::runtime_error("Client is stopped")));
        return future;
      }
      try
      {
        if constexpr (Rpc::correlated)
        {
          const auto id = Rpc::send(*publisher_, *request);
          if (!response_promises_.emplace(id, promise).second)
            throw std::runtime_error("Duplicate DDS request identity");
        }
        else
        {
          response_promises_.push_back(promise);
          try { publisher_->publish(request); }
          catch (...) { response_promises_.pop_back(); throw; }
        }
      }
      catch (...)
      {
        lock.unlock();
        promise->set_exception(std::current_exception());
      }

      return future;
    }

    template <typename DurationT = std::chrono::nanoseconds>
    bool wait_for_service(const DurationT &timeout = std::chrono::nanoseconds(-1))
    {
      const auto timeout_ns = detail::spin_timeout(timeout);
      const auto start = std::chrono::steady_clock::now();
      while (ok() && !stopped_.load(std::memory_order_acquire))
      {
        if (service_is_ready()) return true;
        auto slice = std::chrono::nanoseconds(std::chrono::milliseconds(10));
        if (timeout_ns.count() >= 0)
        {
          const auto elapsed = std::chrono::steady_clock::now() - start;
          if (elapsed >= timeout_ns) return false;
          slice = std::min<std::chrono::nanoseconds>(slice, timeout_ns - elapsed);
        }
        std::this_thread::sleep_for(slice);
      }
      return false;
    }

    bool service_is_ready() const
    {
      if (stopped_.load(std::memory_order_acquire)) return false;
      std::lock_guard<std::mutex> lock(mutex_);
      return publisher_ && subscription_ &&
             publisher_->get_subscriber_count() > 0 &&
             subscription_->get_publisher_count() > 0;
    }

  private:
    template <class Participant>
    void init_entities(Participant participant, const std::string &name, std::shared_ptr<std::mutex> node_mutex)
    {
      RMWQoSProfile rmw_qos_profile_services = rmw_qos_profile_services_default;
      QoS client_qos(KeepLast(10), rmw_qos_profile_services);

      publisher_ = std::make_shared<Publisher<typename T::Request>>(
          participant, "rp/" + name + "_Request", client_qos);

      const auto owner = this->weak_from_this();
      auto resp_cb = Rpc::on_response([this, owner, managed = !owner.expired()](SharedResponse resp, const Identity &id) {
        const auto keep_alive = owner.lock();
        if (managed && !keep_alive) return;
        handle_response(std::move(resp), id);
      });
      auto mutex_to_use = node_mutex ? std::move(node_mutex) : std::make_shared<std::mutex>();
      subscription_ = std::make_shared<Subscription<typename T::Response>>(
          participant, "rp/" + name + "_Response", client_qos,
          std::move(resp_cb), std::move(mutex_to_use));
    }

    Requests response_promises_;
    std::shared_ptr<Publisher<typename T::Request>> publisher_;
    std::shared_ptr<Subscription<typename T::Response>> subscription_;
    mutable std::mutex mutex_;
    std::atomic<bool> stopped_{false};
  };
