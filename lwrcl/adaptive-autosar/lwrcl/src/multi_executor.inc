    MultiThreadedExecutor::MultiThreadedExecutor() : stop_flag_(true) {}

    MultiThreadedExecutor::~MultiThreadedExecutor() { clear(); }

    void MultiThreadedExecutor::add_node(Node::SharedPtr node)
    {
      if (node == nullptr)
      {
        throw std::runtime_error("Error: Node pointer is null, cannot add to executor.");
      }
      std::lock_guard<std::mutex> lock(mutex_);
      if (std::find(nodes_.begin(), nodes_.end(), node) == nodes_.end())
      {
        nodes_.emplace_back(std::move(node));
        dispatch_cache_.reset();
      }
    }

    void MultiThreadedExecutor::remove_node(Node::SharedPtr node)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (node != nullptr)
      {
        nodes_.erase(std::remove(nodes_.begin(), nodes_.end(), node), nodes_.end());
        dispatch_cache_.reset();
      }
    }

    void MultiThreadedExecutor::cancel()
    {
      std::vector<Node::SharedPtr> nodes_snapshot;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        nodes_snapshot = nodes_;
        stop_flag_.store(true);
      }
      for (const auto &node : nodes_snapshot)
      {
        if (node != nullptr && !node->closed_.load())
        {
          node->stop_spin();
        }
      }
    }

    void MultiThreadedExecutor::clear()
    {
      std::vector<Node::SharedPtr> nodes_to_clear;
      std::vector<std::thread> threads_to_join;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        nodes_to_clear.swap(nodes_);
        dispatch_cache_.reset();
        threads_to_join.swap(threads_);
        stop_flag_.store(true);
      }
      for (auto &node : nodes_to_clear)
      {
        if (node != nullptr && !node->closed_.load())
        {
          node->stop_spin();
        }
      }
      for (auto &t : threads_to_join)
      {
        if (t.joinable() && t.get_id() != std::this_thread::get_id())
        {
          t.join();
        }
      }
      for (auto &node : nodes_to_clear)
      {
        if (node != nullptr && !node->closed_.load())
        {
          node->shutdown();
        }
      }
    }

    void MultiThreadedExecutor::spin()
    {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_flag_.store(false);
        for (const auto &node : nodes_)
        {
          threads_.emplace_back([node]() {
            if (node != nullptr && !node->closed_.load())
            {
              lwrcl::spin(node);
            }
          });
        }
      }

      while (true)
      {
        std::thread thread;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (threads_.empty())
          {
            break;
          }
          thread = std::move(threads_.back());
          threads_.pop_back();
        }
        if (thread.joinable())
        {
          thread.join();
        }
      }

      if (global_stop_flag.load())
      {
        clear();
      }
    }

    void MultiThreadedExecutor::spin_some()
    {
      core::dispatch_nodes(mutex_, nodes_, dispatch_cache_, [](const Node::SharedPtr &node) {
        if (node && !node->closed_.load(std::memory_order_acquire)) lwrcl::spin_some(node);
      });
    }

    int MultiThreadedExecutor::get_number_of_threads() const
    {
      std::lock_guard<std::mutex> lock(mutex_);
      return static_cast<int>(threads_.size());
    }
