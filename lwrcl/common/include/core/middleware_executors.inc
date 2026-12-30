    // Shared by Fast DDS, Cyclone DDS, RTI and vSomeIP. Membership changes
    // invalidate the current dispatch snapshot, including inside callbacks.
    class MiddlewareExecutor : public Executor
    {
    public:
      void add_node(Node::SharedPtr node) override;
      void remove_node(Node::SharedPtr node) override;
      void spin_some() override;
      void cancel() override;
      void clear();
      bool is_spinning() const;

    protected:
      struct SpinScope
      {
        explicit SpinScope(MiddlewareExecutor &owner);
        ~SpinScope();
        SpinScope(const SpinScope &) = delete;
        SpinScope &operator=(const SpinScope &) = delete;
        MiddlewareExecutor &executor;
      };

      using Nodes = std::vector<Node::SharedPtr>;
      Nodes snapshot(size_t &generation) const;
      bool stopped() const;
      bool changed(size_t generation) const;
      void poll(const Nodes &nodes, size_t generation, size_t index, size_t stride);

      mutable std::mutex mutex_;
      std::condition_variable changed_cv_;
      Nodes nodes_;
      std::shared_ptr<const decltype(nodes_)> dispatch_cache_;
      std::atomic<size_t> generation_{0};
      std::atomic<bool> cancel_requested_{false};
      bool spinning_ = false;
    };

    class SingleThreadedExecutor : public MiddlewareExecutor
    {
    public:
      using SharedPtr = std::shared_ptr<SingleThreadedExecutor>;
      SingleThreadedExecutor() = default;
      explicit SingleThreadedExecutor(const ExecutorOptions &) : SingleThreadedExecutor() {}
      void spin() override;
    };

    class MultiThreadedExecutor : public MiddlewareExecutor
    {
    public:
      using SharedPtr = std::shared_ptr<MultiThreadedExecutor>;
      explicit MultiThreadedExecutor(size_t number_of_threads = 0) : configured_threads_(number_of_threads) {}
      MultiThreadedExecutor(const ExecutorOptions &, size_t threads = 0)
          : MultiThreadedExecutor(threads) {}

      void spin() override;
      int get_number_of_threads() const;

    private:
      size_t configured_threads_{0};
      std::atomic<size_t> active_threads_{0};
    };
