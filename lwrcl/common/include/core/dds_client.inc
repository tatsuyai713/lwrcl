  template <typename T>
  class Client : public IClient, public std::enable_shared_from_this<Client<T>>
  {
  public:
    using SharedPtr = std::shared_ptr<Client>;
    using SharedRequest = std::shared_ptr<typename T::Request>;
    using SharedResponse = std::shared_ptr<typename T::Response>;
    using SharedFuture = std::shared_future<SharedResponse>;
    using PendingResponse = core::ResponsePromise<SharedResponse>;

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

    void handle_response(SharedResponse response)
    {
      if (stopped_.load(std::memory_order_acquire)) return;
      std::shared_ptr<PendingResponse> promise;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!response_promises_.empty())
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
      std::deque<std::shared_ptr<PendingResponse>> pending;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        sub = std::move(subscription_);
        pub = std::move(publisher_);
        pending.swap(response_promises_);
      }
      if (sub) sub->stop();
      while (!pending.empty())
      {
        try
        {
          pending.front()->set_exception(
              std::make_exception_ptr(std::runtime_error("Client stopped before response received")));
        }
        catch (...) {}
        pending.pop_front();
      }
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

      // Keep the FIFO and publication order identical for concurrent senders.
      std::unique_lock<std::mutex> lock(mutex_);
      if (stopped_.load(std::memory_order_acquire) || !publisher_)
      {
        lock.unlock();
        promise->set_exception(std::make_exception_ptr(std::runtime_error("Client is stopped")));
        return future;
      }
      response_promises_.push_back(promise);
      try
      {
        publisher_->publish(request);
      }
      catch (...)
      {
        response_promises_.pop_back();
        lock.unlock();
        promise->set_exception(std::current_exception());
      }

      return future;
    }

    template <typename DurationT = std::chrono::nanoseconds>
    bool wait_for_service(const DurationT &timeout = std::chrono::nanoseconds(-1))
    {
      const auto timeout_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(timeout);
      const bool infinite = timeout_ns.count() < 0;
      const auto end_time = infinite
                                ? std::chrono::steady_clock::time_point::max()
                                : (std::chrono::steady_clock::now() + timeout_ns);

      while (ok() && !stopped_.load(std::memory_order_acquire))
      {
        if (service_is_ready()) return true;
        if (!infinite && std::chrono::steady_clock::now() >= end_time) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      return service_is_ready();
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

      auto resp_cb = [this](SharedResponse resp) { handle_response(std::move(resp)); };
      auto mutex_to_use = node_mutex ? std::move(node_mutex) : std::make_shared<std::mutex>();
      subscription_ = std::make_shared<Subscription<typename T::Response>>(
          participant, "rp/" + name + "_Response", client_qos,
          std::function<void(SharedResponse)>(std::move(resp_cb)), std::move(mutex_to_use));
    }

    std::deque<std::shared_ptr<PendingResponse>> response_promises_;
    std::shared_ptr<Publisher<typename T::Request>> publisher_;
    std::shared_ptr<Subscription<typename T::Response>> subscription_;
    mutable std::mutex mutex_;
    std::atomic<bool> stopped_{false};
  };
