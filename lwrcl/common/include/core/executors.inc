  // rclcpp::Executor and its executors (Zenoh and Native backends). Included inside namespace
  // lwrcl after Node. The dispatch itself is the node's (Node::spin / try_spin_some); an executor
  // decides which nodes and callback groups run on which threads (see CallbackGroup).
#define LWRCL_HAS_EXECUTOR_BASE 1
  class Executor
  {
  public:
    using SharedPtr = std::shared_ptr<Executor>;
    using WeakPtr = std::weak_ptr<Executor>;

    explicit Executor(const ExecutorOptions &options = ExecutorOptions());
    virtual ~Executor();

    Executor(const Executor &) = delete;
    Executor &operator=(const Executor &) = delete;
    Executor(Executor &&) = delete;
    Executor &operator=(Executor &&) = delete;

    virtual void spin() = 0;

    // As rclcpp: a node or callback group belongs to at most one executor (std::runtime_error
    // otherwise). notify wakes a spinning executor so that it sees the change.
    virtual void add_node(Node::SharedPtr node_ptr, bool notify = true);
    virtual void remove_node(Node::SharedPtr node_ptr, bool notify = true);
    // add_node/remove_node(node->get_node_base_interface()), as rclcpp (rclcpp::Node, LifecycleNode,
    // components). The interface type is complete where these are used (core/node_interfaces.hpp).
    template <typename BaseT, typename = std::enable_if_t<std::is_base_of<node_interfaces::NodeBaseInterface, BaseT>::value>>
    void add_node(const std::shared_ptr<BaseT> &node_ptr, bool notify = true)
    {
      if (!node_ptr) throw std::invalid_argument("node_base is null");
      add_node(node_ptr->lwrcl_shared_node(), notify);
    }
    template <typename BaseT, typename = std::enable_if_t<std::is_base_of<node_interfaces::NodeBaseInterface, BaseT>::value>>
    void remove_node(const std::shared_ptr<BaseT> &node_ptr, bool notify = true)
    {
      if (!node_ptr) throw std::invalid_argument("node_base is null");
      remove_node(node_ptr->lwrcl_shared_node(), notify);
    }
    virtual void add_callback_group(CallbackGroup::SharedPtr group_ptr, Node::SharedPtr node_ptr, bool notify = true);
    template <typename BaseT, typename = std::enable_if_t<std::is_base_of<node_interfaces::NodeBaseInterface, BaseT>::value>>
    void add_callback_group(CallbackGroup::SharedPtr group, const std::shared_ptr<BaseT> &node_base, bool notify = true)
    {
      if (!node_base) throw std::invalid_argument("node_base is null");
      add_callback_group(std::move(group), node_base->lwrcl_shared_node(), notify);
    }
    virtual void remove_callback_group(CallbackGroup::SharedPtr group_ptr, bool notify = true);
    virtual std::vector<CallbackGroup::WeakPtr> get_all_callback_groups();
    virtual std::vector<CallbackGroup::WeakPtr> get_manually_added_callback_groups();
    virtual std::vector<CallbackGroup::WeakPtr> get_automatically_added_callback_groups_from_nodes();

    // Runs the work that is ready now (each subscription's queued messages, due timers), at most
    // until max_duration has passed (0: no limit). Does not wait.
    virtual void spin_some(std::chrono::nanoseconds max_duration = std::chrono::nanoseconds(0));
    // Runs work until none is ready or max_duration has passed (0: no limit). Does not wait.
    virtual void spin_all(std::chrono::nanoseconds max_duration);
    // Waits up to timeout (negative: no limit) and runs at most one callback.
    // Returns at timeout, after work, on cancel() or shutdown.
    virtual void spin_once(std::chrono::nanoseconds timeout = std::chrono::nanoseconds(-1));

    template <typename RepT = int64_t, typename T = std::milli>
    void spin_node_once(Node::SharedPtr node, std::chrono::duration<RepT, T> timeout = std::chrono::duration<RepT, T>(-1))
    {
      NodeScope scope(*this, std::move(node));
      spin_once(detail::spin_timeout(timeout));
    }
    void spin_node_some(Node::SharedPtr node)
    {
      NodeScope scope(*this, std::move(node));
      spin_some();
    }
    void spin_node_all(Node::SharedPtr node, std::chrono::nanoseconds max_duration)
    {
      NodeScope scope(*this, std::move(node));
      spin_all(max_duration);
    }

    template <typename BaseT, typename RepT = int64_t, typename T = std::milli,
              typename = std::enable_if_t<std::is_base_of<node_interfaces::NodeBaseInterface, BaseT>::value>>
    void spin_node_once(const std::shared_ptr<BaseT> &base,
                        std::chrono::duration<RepT, T> timeout = std::chrono::duration<RepT, T>(-1))
    {
      if (!base) throw std::invalid_argument("node_base is null");
      spin_node_once(base->lwrcl_shared_node(), timeout);
    }
    template <typename BaseT, typename = std::enable_if_t<std::is_base_of<node_interfaces::NodeBaseInterface, BaseT>::value>>
    void spin_node_some(const std::shared_ptr<BaseT> &base)
    {
      if (!base) throw std::invalid_argument("node_base is null");
      spin_node_some(base->lwrcl_shared_node());
    }

    // Spins until the future is ready (SUCCESS), the timeout runs out (TIMEOUT) or cancel() /
    // shutdown (INTERRUPTED). Any future-like type with wait_for(): std::future,
    // std::shared_future, Client<T>::FutureAndRequestId and the other request futures.
    template <typename FutureT, typename TimeRepT = int64_t, typename TimeT = std::milli>
    FutureReturnCode spin_until_future_complete(
        const FutureT &future, std::chrono::duration<TimeRepT, TimeT> timeout = std::chrono::duration<TimeRepT, TimeT>(-1))
    {
      if (future.wait_for(std::chrono::seconds(0)) == std::future_status::ready) return SUCCESS;
      const auto timeout_ns = detail::spin_timeout(timeout);
      const auto start = std::chrono::steady_clock::now();
      SpinningScope spinning(*this, "spin_until_future_complete() called while already spinning");
      while (lwrcl::ok() && !cancel_requested_.load(std::memory_order_acquire))
      {
        auto slice = std::chrono::nanoseconds(std::chrono::milliseconds(1));
        if (timeout_ns.count() >= 0)
        {
          const auto elapsed = std::chrono::steady_clock::now() - start;
          slice = elapsed >= timeout_ns ? std::chrono::nanoseconds::zero()
                                       : std::min<std::chrono::nanoseconds>(slice, timeout_ns - elapsed);
        }
        spin_once_impl(slice);
        if (future.wait_for(std::chrono::seconds(0)) == std::future_status::ready) return SUCCESS;
        if (timeout_ns.count() >= 0 && std::chrono::steady_clock::now() - start >= timeout_ns) return TIMEOUT;
      }
      return INTERRUPTED;
    }

    // Stops spin() (also one that starts after this call: LWRCL keeps the request until the
    // next spin consumes it, so a cancel() that races with the start of spin() is not lost).
    void cancel();
    bool is_spinning() { return spinning_.load(std::memory_order_acquire); }
    // LWRCL: removes every node and group.
    void clear();

  protected:
    struct Entry
    {
      Node::SharedPtr node;
      bool whole_node = false;                     // added with add_node()
      std::vector<CallbackGroup::WeakPtr> groups;  // added with add_callback_group()
    };
    struct Target
    {
      Node::SharedPtr node;
      bool whole_node;
    };
    class SpinningScope
    {
    public:
      SpinningScope(Executor &executor, const char *what) : executor_(executor)
      {
        if (executor_.spinning_.exchange(true, std::memory_order_acq_rel)) throw std::runtime_error(what);
      }
      ~SpinningScope()
      {
        // A cancellation during this spin must not skip the next call.
        executor_.cancel_requested_.store(false, std::memory_order_release);
        executor_.spinning_.store(false, std::memory_order_release);
      }

    private:
      Executor &executor_;
    };
    class NodeScope
    {
    public:
      NodeScope(Executor &executor, Node::SharedPtr node) : executor_(executor), node_(std::move(node))
      {
        executor_.add_node(node_, false);
      }
      ~NodeScope()
      {
        try { executor_.remove_node(node_, false); } catch (...) {}
      }

    private:
      Executor &executor_;
      Node::SharedPtr node_;
    };

    std::vector<Entry> snapshot() const;
    uint64_t generation() const { return generation_.load(std::memory_order_acquire); }
    // One dispatch pass over all entries; true if any callback ran.
    bool dispatch_once(const std::vector<Entry> &entries, uint64_t synced);
    void spin_once_impl(std::chrono::nanoseconds timeout);
    void wake_nodes(const std::vector<Entry> &entries);

    ExecutorOptions options_;
    mutable std::mutex mutex_;
    std::vector<Entry> entries_;
    std::shared_ptr<const std::vector<Target>> dispatch_cache_;
    std::atomic<uint64_t> generation_{0};
    std::atomic<size_t> next_node_{0};
    std::atomic<bool> spinning_{false};
    std::atomic<bool> cancel_requested_{false};
  };

  namespace executors
  {
    // rclcpp::executors::SingleThreadedExecutor. With one node, spin() waits on that node's
    // events for up to 100 ms. With several, it polls them (1 ms when idle).
    class SingleThreadedExecutor : public Executor
    {
    public:
      using SharedPtr = std::shared_ptr<SingleThreadedExecutor>;
      explicit SingleThreadedExecutor(const ExecutorOptions &options = ExecutorOptions()) : Executor(options) {}
      ~SingleThreadedExecutor() override;
      void spin() override;
    };

    // rclcpp::executors::StaticSingleThreadedExecutor (deprecated in later ROS 2 releases): the
    // SingleThreadedExecutor.
    class StaticSingleThreadedExecutor : public SingleThreadedExecutor
    {
    public:
      using SharedPtr = std::shared_ptr<StaticSingleThreadedExecutor>;
      explicit StaticSingleThreadedExecutor(const ExecutorOptions &options = ExecutorOptions())
          : SingleThreadedExecutor(options) {}
    };

    // rclcpp::executors::MultiThreadedExecutor: number_of_threads threads (0: as rclcpp,
    // max(hardware threads, 2)) run the nodes' dispatch loops. Callbacks
    // of a MutuallyExclusive group never overlap (a busy group is skipped, not waited for);
    // callbacks of a Reentrant group may run in parallel. A worker serving several nodes
    // polls them in turn and sleeps at most 1 ms when idle.
    class MultiThreadedExecutor : public Executor
    {
    public:
      using SharedPtr = std::shared_ptr<MultiThreadedExecutor>;
      explicit MultiThreadedExecutor(const ExecutorOptions &options = ExecutorOptions(), size_t number_of_threads = 0,
                                     bool yield_before_execute = false,
                                     std::chrono::nanoseconds timeout = std::chrono::nanoseconds(-1));
      // LWRCL's former constructor.
      explicit MultiThreadedExecutor(size_t number_of_threads)
          : MultiThreadedExecutor(ExecutorOptions(), number_of_threads) {}
      ~MultiThreadedExecutor() override;
      void spin() override;
      size_t get_number_of_threads();

    private:
      size_t number_of_threads_;
      bool yield_before_execute_;
      std::chrono::nanoseconds timeout_;
    };
  } // namespace executors

  namespace experimental
  {
    namespace executors
    {
      // rclcpp::experimental::executors::EventsQueue / SimpleEventsQueue: accepted for the
      // constructor; LWRCL's dispatch is already event driven and keeps no separate queue.
      class EventsQueue
      {
      public:
        using UniquePtr = std::unique_ptr<EventsQueue>;
        virtual ~EventsQueue() = default;
      };
      class SimpleEventsQueue : public EventsQueue
      {
      };

      // rclcpp::experimental::executors::EventsExecutor: the SingleThreadedExecutor (LWRCL's
      // single-node spin is woken by events, not polling). execute_timers_separate_thread is
      // not used.
      class EventsExecutor : public lwrcl::executors::SingleThreadedExecutor
      {
      public:
        using SharedPtr = std::shared_ptr<EventsExecutor>;
        explicit EventsExecutor(EventsQueue::UniquePtr events_queue = std::make_unique<SimpleEventsQueue>(),
                                bool execute_timers_separate_thread = false,
                                const ExecutorOptions &options = ExecutorOptions())
            : SingleThreadedExecutor(options)
        {
          (void)events_queue;
          (void)execute_timers_separate_thread;
        }
      };
    } // namespace executors
  } // namespace experimental
