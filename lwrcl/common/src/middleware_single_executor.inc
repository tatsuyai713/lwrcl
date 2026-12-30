    MiddlewareExecutor::SpinScope::SpinScope(MiddlewareExecutor &owner) : executor(owner)
    {
      std::lock_guard<std::mutex> lock(executor.mutex_);
      if (executor.spinning_) throw std::runtime_error("Executor is already spinning");
      executor.spinning_ = true;
    }

    MiddlewareExecutor::SpinScope::~SpinScope()
    {
      // Consume cancellation once, even on exceptions. A request that races
      // with startup is never overwritten by a separate stop-flag reset.
      std::lock_guard<std::mutex> lock(executor.mutex_);
      executor.cancel_requested_.store(false, std::memory_order_release);
      executor.spinning_ = false;
    }

    bool MiddlewareExecutor::is_spinning() const
    {
      std::lock_guard<std::mutex> lock(mutex_);
      return spinning_;
    }

    void MiddlewareExecutor::add_node(Node::SharedPtr node)
    {
      if (!node) throw std::runtime_error("Cannot add a null node to the executor");
      std::lock_guard<std::mutex> lock(mutex_);
      if (std::find(nodes_.begin(), nodes_.end(), node) != nodes_.end()) return;
      nodes_.push_back(std::move(node));
      dispatch_cache_.reset();
      generation_.fetch_add(1, std::memory_order_release);
      changed_cv_.notify_all();
    }

    void MiddlewareExecutor::remove_node(Node::SharedPtr node)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto it = std::find(nodes_.begin(), nodes_.end(), node);
      if (it == nodes_.end()) return;
      nodes_.erase(it);
      dispatch_cache_.reset();
      generation_.fetch_add(1, std::memory_order_release);
      changed_cv_.notify_all();
    }

    void MiddlewareExecutor::clear()
    {
      Nodes removed;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        removed.swap(nodes_);
        dispatch_cache_.reset();
        if (spinning_) cancel_requested_.store(true, std::memory_order_release);
        generation_.fetch_add(1, std::memory_order_release);
      }
      // A node destructor can wait for callbacks that also use this executor.
      changed_cv_.notify_all();
    }

    void MiddlewareExecutor::cancel()
    {
      std::lock_guard<std::mutex> lock(mutex_);
      cancel_requested_.store(true, std::memory_order_release);
      changed_cv_.notify_all();
    }

    MiddlewareExecutor::Nodes MiddlewareExecutor::snapshot(size_t &generation) const
    {
      std::lock_guard<std::mutex> lock(mutex_);
      generation = generation_.load(std::memory_order_acquire);
      return nodes_;
    }

    bool MiddlewareExecutor::stopped() const
    {
      return global_stop_flag.load(std::memory_order_acquire) || cancel_requested_.load(std::memory_order_acquire);
    }

    bool MiddlewareExecutor::changed(size_t generation) const
    {
      return generation_.load(std::memory_order_acquire) != generation;
    }

    void MiddlewareExecutor::spin_some()
    {
      SpinScope guard(*this);
      const auto generation = generation_.load(std::memory_order_acquire);
      core::dispatch_nodes(mutex_, nodes_, dispatch_cache_, [&](const Node::SharedPtr &node) {
        if (stopped() || node->closed_.load(std::memory_order_acquire)) return;
        if (changed(generation))
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (std::find(nodes_.begin(), nodes_.end(), node) == nodes_.end()) return;
        }
        lwrcl::spin_some(node);
      });
    }

    void MiddlewareExecutor::poll(const Nodes &nodes, size_t generation, size_t index, size_t stride)
    {
      while (!stopped() && !changed(generation))
      {
        bool open = false, did_work = false;
        for (size_t i = index; i < nodes.size(); i += stride)
        {
          if (stopped() || changed(generation)) return;
          if (nodes[i]->closed_.load(std::memory_order_acquire)) continue;
          open = true;
          if (nodes[i]->try_spin_some()) did_work = true;
        }
        if (!open) return;
        if (!did_work)
        {
          std::unique_lock<std::mutex> lock(mutex_);
          changed_cv_.wait_for(lock, std::chrono::milliseconds(1), [&] { return stopped() || changed(generation); });
        }
      }
    }

    void SingleThreadedExecutor::spin()
    {
      SpinScope guard(*this);
      while (!stopped())
      {
        size_t generation;
        const auto nodes = snapshot(generation);
        poll(nodes, generation, 0, 1);
        if (!changed(generation)) return;
      }
    }
