  void lwrcl_signal_handler(int signal)
  {
    if (signal == SIGINT || signal == SIGTERM)
    {
      static const char message[] = "SIGINT/SIGTERM received, shutting down...\n";
      (void)::write(STDERR_FILENO, message, sizeof(message) - 1);
      global_stop_flag.store(true, std::memory_order_release);
      s_signal_status = signal;
    }
  }

  namespace executors
  {
    SingleThreadedExecutor::SingleThreadedExecutor() : stop_flag_(true) {}

    SingleThreadedExecutor::~SingleThreadedExecutor()
    {
      cancel();
      clear();
    }

    void SingleThreadedExecutor::add_node(Node::SharedPtr node)
    {
      if (node == nullptr) throw std::runtime_error("Error: Node pointer is null, cannot add to executor.");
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
        if (node != nullptr && !node->closed_.load(std::memory_order_acquire))
        {
          node->stop_spin();
        }
      }
      nodes_.clear();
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
        if (node != nullptr && !node->closed_.load(std::memory_order_acquire))
        {
          node->stop_spin();
        }
      }
    }

    void SingleThreadedExecutor::spin()
    {
      if (cancel_requested_.exchange(false, std::memory_order_acq_rel)) return;
      stop_flag_.store(false, std::memory_order_release);

      std::vector<Node::SharedPtr> snapshot;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot = nodes_;
      }
      if (snapshot.empty()) return;

      if (snapshot.size() == 1)
      {
        if (snapshot[0] && !snapshot[0]->closed_.load(std::memory_order_acquire))
        {
          lwrcl::spin(snapshot[0]);
        }
        return;
      }

      while (!stop_flag_.load(std::memory_order_acquire) &&
             !global_stop_flag.load(std::memory_order_acquire))
      {
        bool any_work = false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          snapshot = nodes_;
        }
        for (const auto &node : snapshot)
        {
          if (node != nullptr && !node->closed_.load(std::memory_order_acquire))
          {
            if (node->try_spin_some()) any_work = true;
          }
        }
        if (!any_work)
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

    MultiThreadedExecutor::MultiThreadedExecutor(size_t number_of_threads)
        : stop_flag_(true), configured_threads_(number_of_threads)
    {
    }

    MultiThreadedExecutor::~MultiThreadedExecutor()
    {
      cancel();
      std::vector<std::thread> to_join;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        to_join.swap(threads_);
      }
      for (auto &t : to_join)
      {
        if (t.joinable())
        {
          if (t.get_id() == std::this_thread::get_id()) t.detach();
          else t.join();
        }
      }
      clear();
    }

    void MultiThreadedExecutor::add_node(Node::SharedPtr node)
    {
      if (node == nullptr) throw std::runtime_error("Error: Node pointer is null, cannot add to executor.");
      std::lock_guard<std::mutex> lock(mutex_);
      if (std::find(nodes_.begin(), nodes_.end(), node) == nodes_.end())
      {
        nodes_.emplace_back(std::move(node));
      }
    }

    void MultiThreadedExecutor::remove_node(Node::SharedPtr node)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (node != nullptr)
      {
        nodes_.erase(std::remove(nodes_.begin(), nodes_.end(), node), nodes_.end());
      }
    }

    void MultiThreadedExecutor::cancel()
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
        if (node != nullptr && !node->closed_.load(std::memory_order_acquire))
        {
          node->stop_spin();
        }
      }
    }

    void MultiThreadedExecutor::clear()
    {
      cancel();
      std::vector<std::thread> to_join;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        to_join.swap(threads_);
        nodes_.clear();
      }
      for (auto &t : to_join)
      {
        if (t.joinable())
        {
          if (t.get_id() == std::this_thread::get_id()) t.detach();
          else t.join();
        }
      }
    }

    void MultiThreadedExecutor::spin()
    {
      if (cancel_requested_.exchange(false, std::memory_order_acq_rel)) return;

      std::vector<Node::SharedPtr> nodes_snapshot;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_flag_.store(false, std::memory_order_release);
        nodes_snapshot = nodes_;
      }
      if (nodes_snapshot.empty()) return;

      active_threads_.store(nodes_snapshot.size(), std::memory_order_release);
      {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto &node : nodes_snapshot)
        {
          threads_.emplace_back([this, node]() {
            if (node != nullptr && !node->closed_.load(std::memory_order_acquire) &&
                !stop_flag_.load(std::memory_order_acquire))
            {
              lwrcl::spin(node);
            }
          });
        }
      }

      std::vector<std::thread> local_threads;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        local_threads.swap(threads_);
      }
      for (auto &t : local_threads)
      {
        if (t.joinable()) t.join();
      }
      active_threads_.store(0, std::memory_order_release);
    }

    void MultiThreadedExecutor::spin_some()
    {
      core::dispatch_nodes(mutex_, nodes_, [](const Node::SharedPtr &node) {
        if (node && !node->closed_.load(std::memory_order_acquire)) lwrcl::spin_some(node);
      });
    }

    int MultiThreadedExecutor::get_number_of_threads() const
    {
      size_t active = active_threads_.load(std::memory_order_acquire);
      if (active > 0) return static_cast<int>(active);
      if (configured_threads_ > 0) return static_cast<int>(configured_threads_);
      return static_cast<int>(nodes_.size());
    }
  } // namespace executors
