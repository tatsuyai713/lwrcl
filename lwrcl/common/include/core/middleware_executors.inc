    class SingleThreadedExecutor : public Executor
    {
    public:
      SingleThreadedExecutor();
      ~SingleThreadedExecutor();

      SingleThreadedExecutor(const SingleThreadedExecutor &) = delete;
      SingleThreadedExecutor &operator=(const SingleThreadedExecutor &) = delete;
      SingleThreadedExecutor(SingleThreadedExecutor &&) = delete;
      SingleThreadedExecutor &operator=(SingleThreadedExecutor &&) = delete;

      void add_node(Node::SharedPtr node);
      void remove_node(Node::SharedPtr node);
      void spin();
      void spin_some();
      void clear();
      void cancel();

    private:
      std::vector<Node::SharedPtr> nodes_;
      std::atomic<bool> stop_flag_;
      std::atomic<bool> cancel_requested_{false};
      std::mutex mutex_;
    };

    class MultiThreadedExecutor : public Executor
    {
    public:
      explicit MultiThreadedExecutor(size_t number_of_threads = 0);
      MultiThreadedExecutor(const ExecutorOptions &, size_t threads = 0)
          : MultiThreadedExecutor(threads) {}
      ~MultiThreadedExecutor() override;

      MultiThreadedExecutor(const MultiThreadedExecutor &) = delete;
      MultiThreadedExecutor &operator=(const MultiThreadedExecutor &) = delete;
      MultiThreadedExecutor(MultiThreadedExecutor &&) = delete;
      MultiThreadedExecutor &operator=(MultiThreadedExecutor &&) = delete;

      void add_node(Node::SharedPtr node);
      void remove_node(Node::SharedPtr node);
      void spin();
      void spin_some();
      void cancel();
      void clear();
      int get_number_of_threads() const;

    private:
      std::vector<Node::SharedPtr> nodes_;
      std::vector<std::thread> threads_;
      std::atomic<bool> stop_flag_;
      std::atomic<bool> cancel_requested_{false};
      size_t configured_threads_{0};
      std::atomic<size_t> active_threads_{0};
      mutable std::mutex mutex_;
    };
