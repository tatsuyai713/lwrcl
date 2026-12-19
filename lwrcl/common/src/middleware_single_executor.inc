    SingleThreadedExecutor::SingleThreadedExecutor() : stop_flag_(true) {}

    SingleThreadedExecutor::~SingleThreadedExecutor()
    {
      cancel();
      clear();
    }

    void SingleThreadedExecutor::add_node(Node::SharedPtr node)
    {
      if (node == nullptr)
      {
        throw std::runtime_error("Error: Node pointer is null, cannot add to executor.");
      }
      std::lock_guard<std::mutex> lock(mutex_);
      if (std::find(nodes_.begin(), nodes_.end(), node) == nodes_.end())
      {
        nodes_.emplace_back(std::move(node));
      }
    }

    void SingleThreadedExecutor::remove_node(Node::SharedPtr node)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (node != nullptr)
      {
        nodes_.erase(std::remove(nodes_.begin(), nodes_.end(), node), nodes_.end());
      }
    }

    void SingleThreadedExecutor::clear()
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (auto &node : nodes_)
      {
        if (node != nullptr)
        {
          node->stop_spin();
        }
      }
      nodes_.clear();
      stop_flag_.store(true, std::memory_order_release);
    }

    void SingleThreadedExecutor::cancel()
    {
      cancel_requested_.store(true, std::memory_order_release);
      stop_flag_.store(true, std::memory_order_release);
      std::vector<Node::SharedPtr> snapshot;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot = nodes_;
      }
      for (const auto &node : snapshot)
      {
        if (node != nullptr)
        {
          node->stop_spin();
        }
      }
    }

    void SingleThreadedExecutor::spin()
    {
      if (cancel_requested_.exchange(false, std::memory_order_acq_rel))
      {
        return;
      }
      stop_flag_.store(false, std::memory_order_release);
      while (!global_stop_flag.load(std::memory_order_acquire) &&
             !stop_flag_.load(std::memory_order_acquire))
      {
        bool did_work = false;
        std::vector<Node::SharedPtr> nodes_snapshot;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          nodes_snapshot = nodes_;
        }
        for (const auto &node : nodes_snapshot)
        {
          if (node != nullptr && !node->closed_.load(std::memory_order_acquire))
          {
            if (node->try_spin_some()) did_work = true;
          }
        }
        if (!did_work)
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      }
    }

    void SingleThreadedExecutor::spin_some()
    {
      core::dispatch_nodes(mutex_, nodes_, [](const Node::SharedPtr &node) {
        if (node && !node->closed_.load(std::memory_order_acquire)) lwrcl::spin_some(node);
      });
    }
