    MultiThreadedExecutor::MultiThreadedExecutor(const ExecutorOptions &options, size_t number_of_threads,
                                                 bool /*yield_before_execute*/, std::chrono::nanoseconds /*timeout*/)
        : Executor(options),
          number_of_threads_(number_of_threads > 0
                                 ? number_of_threads
                                 : std::max<size_t>(std::thread::hardware_concurrency(), 2))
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
        const auto entries = snapshot();
        if (entries.empty()) break;
        // Threads are spread over the nodes (at least one per node). Per node, one thread at a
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
        const size_t singles = entries.size() - multi.size();
        const size_t count = multi.empty() ? singles
                                           : singles + std::max(number_of_threads_ > singles ? number_of_threads_ - singles : 0,
                                                                multi.size());
        std::vector<std::mutex> wait_mutexes(entries.size());
        std::mutex done_mutex;
        std::condition_variable done_cv;
        size_t running = count;
        std::atomic<bool> leave{false};
        std::vector<std::thread> threads;
        threads.reserve(count);
        for (size_t i = 0; i < count; ++i)
        {
          size_t index = 0;
          if (i < entries.size())
            index = i;  // every entry gets one thread
          else
            index = multi[(i - entries.size()) % multi.size()];
          threads.emplace_back([&, index] {
            const Entry &entry = entries[index];
            if (single[index])
            {
              detail::DispatchScope scope(this, true, false);
              while (!leave.load(std::memory_order_acquire) && !stopped() && node_usable(entry.node))
              {
                entry.node->wait_for_work(std::chrono::milliseconds(100));
                entry.node->try_spin_some();
              }
            }
            else
            {
              detail::DispatchScope scope(this, entry.whole_node, true);
              while (!leave.load(std::memory_order_acquire) && !stopped() && node_usable(entry.node))
              {
                {
                  std::lock_guard<std::mutex> lead(wait_mutexes[index]);
                  if (leave.load(std::memory_order_acquire) || stopped()) break;
                  auto wait = std::chrono::nanoseconds(std::chrono::milliseconds(100));
                  if (detail::take_skipped_flag()) wait = std::chrono::milliseconds(1);
                  entry.node->wait_for_work(wait);
                }
                entry.node->try_spin_some();
              }
            }
            std::lock_guard<std::mutex> lock(done_mutex);
            if (--running == 0) done_cv.notify_all();
          });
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
      }
      cancel_requested_.store(false, std::memory_order_release);
    }
