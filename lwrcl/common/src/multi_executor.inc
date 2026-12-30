    void MultiThreadedExecutor::spin()
    {
      SpinScope guard(*this);
      while (!stopped())
      {
        size_t generation;
        auto nodes = snapshot(generation);
        nodes.erase(std::remove_if(nodes.begin(), nodes.end(), [](const auto &node) {
          return node->closed_.load(std::memory_order_acquire);
        }), nodes.end());
        if (nodes.empty()) return;
        const size_t count = configured_threads_ ? std::min(configured_threads_, nodes.size()) : nodes.size();

        // Only spin() owns and joins workers. cancel(), remove_node() and
        // clear() can safely be called from a callback on any worker.
        std::vector<std::thread> workers;
        workers.reserve(count);
        std::exception_ptr failure;
        size_t running = 0;
        std::unique_lock<std::mutex> lock(mutex_);
        active_threads_.store(count, std::memory_order_release);
        try
        {
          for (size_t i = 0; i < count && !stopped() && !changed(generation); ++i)
          {
            workers.emplace_back([&, i] {
              std::exception_ptr error;
              try
              {
                // Keep the transport wait set when a worker has a dedicated node.
                if (i + count < nodes.size()) poll(nodes, generation, i, count);
                else if (!stopped() && !changed(generation)) lwrcl::spin(nodes[i]);
              }
              catch (...)
              {
                error = std::current_exception();
              }
              std::lock_guard<std::mutex> done(mutex_);
              if (error && !failure) failure = error;
              if (--running == 0 || error) changed_cv_.notify_all();
            });
            ++running;
          }
        }
        catch (...)
        {
          // A thread constructor failed. Join all workers that did start.
          failure = std::current_exception();
        }

        while (running != 0)
        {
          if (failure) cancel_requested_.store(true, std::memory_order_release);
          if (!stopped() && !changed(generation))
          {
            changed_cv_.wait_for(lock, std::chrono::milliseconds(100));
            continue;
          }
          // A node may reset its stop flag on entry after the first wakeup.
          // Retry until all workers confirm their exit, outside the list lock.
          lock.unlock();
          for (const auto &node : nodes) node->stop_spin();
          lock.lock();
          changed_cv_.wait_for(lock, std::chrono::milliseconds(10), [&] { return running == 0; });
        }
        lock.unlock();
        for (auto &worker : workers) worker.join();
        active_threads_.store(0, std::memory_order_release);
        if (failure) std::rethrow_exception(failure);
        if (!changed(generation)) return;
      }
    }

    int MultiThreadedExecutor::get_number_of_threads() const
    {
      const size_t active = active_threads_.load(std::memory_order_acquire);
      if (active > 0) return static_cast<int>(active);
      if (configured_threads_ > 0) return static_cast<int>(configured_threads_);
      std::lock_guard<std::mutex> lock(mutex_);
      return static_cast<int>(nodes_.size());
    }
