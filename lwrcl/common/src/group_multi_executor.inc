    MultiThreadedExecutor::MultiThreadedExecutor(const ExecutorOptions &options, size_t number_of_threads,
                                                 bool yield_before_execute, std::chrono::nanoseconds timeout)
        : Executor(options),
          number_of_threads_(number_of_threads > 0
                                 ? number_of_threads
                                 : std::max<size_t>(std::thread::hardware_concurrency(), 2)),
          yield_before_execute_(yield_before_execute),
          timeout_(timeout.count() < 0 ? std::chrono::milliseconds(100)
                                       : std::min<std::chrono::nanoseconds>(timeout, std::chrono::milliseconds(100)))
    {
    }

    MultiThreadedExecutor::~MultiThreadedExecutor()
    {
      cancel();
    }

    size_t MultiThreadedExecutor::get_number_of_threads()
    {
      return number_of_threads_;
    }

    void MultiThreadedExecutor::spin()
    {
      SpinningScope spinning(*this, "spin() called while already spinning");
      if (cancel_requested_.exchange(false, std::memory_order_acq_rel)) return;
      auto stopped = [this] {
        return cancel_requested_.load(std::memory_order_acquire) || !lwrcl::ok();
      };
      while (!stopped())
      {
        const uint64_t synced = generation();
        auto entries = snapshot();
        // Closed nodes cannot wait for work. Relaunching their workers would spin forever.
        entries.erase(std::remove_if(entries.begin(), entries.end(), [](const Entry &entry) {
          return !node_usable(entry.node);
        }), entries.end());
        if (entries.empty()) break;
        // Spread the available workers over the nodes. Per node, one thread at a
        // time waits for work (leader/followers, as rclcpp's wait mutex): it then hands the wait
        // over and dispatches, so idle threads cost no wakeups. A busy MutuallyExclusive group is
        // skipped (try_lock): its callbacks never overlap and never block a thread; Reentrant
        // callbacks run on several threads at once.
        // A whole node with only its default group runs one callback at a time anyway: it gets a
        // single thread that waits and dispatches like spin(node), without the hand-over.
        std::vector<char> single(entries.size(), 0);
        std::vector<size_t> multi;
        for (size_t i = 0; i < entries.size(); ++i)
        {
          single[i] = entries[i].whole_node && entries[i].node->lwrcl_callback_groups().size() == 1;
          if (!single[i]) multi.push_back(i);
        }
        const size_t count = multi.empty() ? std::min(number_of_threads_, entries.size()) : number_of_threads_;
        std::vector<std::mutex> wait_mutexes(entries.size());
        std::mutex done_mutex;
        std::condition_variable done_cv;
        size_t running = count;
        std::atomic<bool> leave{false};
        std::vector<std::thread> threads;
        threads.reserve(count);
        std::exception_ptr failure;
        auto active = [&] {
          return !leave.load(std::memory_order_acquire) && !stopped() && generation() == synced;
        };
        auto dispatch = [&](const Entry &entry) {
          if (yield_before_execute_) std::this_thread::yield();
          return entry.node->try_spin_some();
        };
        auto run = [&](size_t index) {
          if (index + count < entries.size())
          {
            // More nodes than workers: each worker serves its own disjoint set.
            const auto wait = std::min<std::chrono::nanoseconds>(timeout_, std::chrono::milliseconds(1));
            while (active())
            {
              const Entry *first = nullptr;
              bool work = false;
              for (size_t i = index; i < entries.size() && active(); i += count)
              {
                const Entry &entry = entries[i];
                if (!node_usable(entry.node)) continue;
                if (!first) first = &entry;
                detail::DispatchScope scope(this, entry.whole_node, false);
                if (dispatch(entry)) work = true;
              }
              if (!first) return;
              if (!work && active())
              {
                detail::DispatchScope scope(this, first->whole_node, false);
                first->node->wait_for_work(wait);
              }
            }
            return;
          }
          const Entry &entry = entries[index];
          detail::DispatchScope scope(this, entry.whole_node, !single[index]);
          while (active() && node_usable(entry.node))
          {
            if (single[index])
            {
              entry.node->wait_for_work(timeout_);
            }
            else
            {
              std::lock_guard<std::mutex> lead(wait_mutexes[index]);
              if (!active() || !node_usable(entry.node)) break;
              auto wait = timeout_;
              if (detail::take_skipped_flag())
                wait = std::min<std::chrono::nanoseconds>(wait, std::chrono::milliseconds(1));
              entry.node->wait_for_work(wait);
            }
            if (active() && node_usable(entry.node)) dispatch(entry);
          }
        };
        try
        {
          for (size_t i = 0; i < count; ++i)
          {
            const size_t index = i < entries.size() ? i : multi[(i - entries.size()) % multi.size()];
            threads.emplace_back([&, index] {
              try
              {
                run(index);
              }
              catch (...)
              {
                std::lock_guard<std::mutex> lock(done_mutex);
                if (!failure) failure = std::current_exception();
                leave.store(true, std::memory_order_release);
              }
              std::lock_guard<std::mutex> lock(done_mutex);
              if (--running == 0) done_cv.notify_all();
            });
          }
        }
        catch (...)
        {
          // Joining is mandatory even if starting a later worker failed.
          leave.store(true, std::memory_order_release);
          for (auto &t : threads) t.join();
          throw;
        }
        {
          // Supervise: leave on cancel()/shutdown or when nodes or groups change (then the list
          // is read again). wait_for_work() returns at the latest after 100 ms.
          std::unique_lock<std::mutex> lock(done_mutex);
          while (running > 0)
          {
            if (done_cv.wait_for(lock, std::chrono::milliseconds(50), [&] { return running == 0; })) break;
            bool regroup = false;  // a single-thread node created a callback group
            for (size_t i = 0; i < entries.size() && !regroup; ++i)
              regroup = single[i] && entries[i].node->lwrcl_callback_groups().size() != 1;
            if (stopped() || generation() != synced || regroup)
            {
              leave.store(true, std::memory_order_release);
              lock.unlock();
              wake_nodes(entries);
              lock.lock();
            }
          }
        }
        for (auto &t : threads) t.join();
        if (failure) std::rethrow_exception(failure);
      }
    }
