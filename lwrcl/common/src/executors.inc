  void lwrcl_signal_handler(int signal)
  {
    if (signal == SIGINT || signal == SIGTERM)
    {
      // Quiet like rclcpp: no console line on SIGINT/SIGTERM.
      global_stop_flag.store(true, std::memory_order_release);
      s_signal_status = signal;
    }
  }

  // ---- Executor (core/executors.inc) ----

  namespace
  {
    bool node_usable(const Node::SharedPtr &node)
    {
      return node && !node->closed_.load(std::memory_order_acquire);
    }

    bool weak_equals(const CallbackGroup::WeakPtr &weak, const CallbackGroup *group)
    {
      auto locked = weak.lock();
      return locked.get() == group;
    }
  } // namespace

  Executor::Executor(const ExecutorOptions &options) : options_(options) {}

  Executor::~Executor()
  {
    cancel();
    clear();
  }

  std::vector<Executor::Entry> Executor::snapshot() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return entries_;
  }

  void Executor::wake_nodes(const std::vector<Entry> &entries)
  {
    for (const auto &entry : entries)
    {
      if (node_usable(entry.node)) entry.node->stop_spin();
    }
  }

  void Executor::add_node(Node::SharedPtr node_ptr, bool notify)
  {
    if (!node_ptr) throw std::invalid_argument("Error: Node pointer is null, cannot add to executor.");
    if (node_ptr->get_associated_with_executor_atomic().exchange(true))
    {
      throw std::runtime_error(std::string("Node '") + node_ptr->get_fully_qualified_name() +
                               "' has already been added to an executor.");
    }
    // As rclcpp: the node's automatically added groups (also ones created later) belong to this
    // executor unless one was added to an executor by itself.
    for (const auto &weak : node_ptr->lwrcl_callback_groups())
    {
      auto group = weak.lock();
      if (group && group->automatically_add_to_executor_with_node() && !group->lwrcl_owner())
        group->get_associated_with_executor_atomic().store(true);
    }
    std::vector<Entry> wake;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto it = std::find_if(entries_.begin(), entries_.end(), [&](const Entry &e) { return e.node == node_ptr; });
      if (it == entries_.end())
      {
        entries_.push_back(Entry{node_ptr, true, {}});
      }
      else
      {
        it->whole_node = true;
      }
      generation_.fetch_add(1, std::memory_order_acq_rel);
      if (notify && spinning_.load(std::memory_order_acquire)) wake = entries_;
    }
    wake_nodes(wake);
  }

  void Executor::remove_node(Node::SharedPtr node_ptr, bool notify)
  {
    if (!node_ptr) throw std::invalid_argument("Error: Node pointer is null, cannot remove from executor.");
    std::vector<Entry> wake;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto it = std::find_if(entries_.begin(), entries_.end(),
                             [&](const Entry &e) { return e.node == node_ptr && e.whole_node; });
      if (it == entries_.end()) throw std::runtime_error("Node needs to be associated with this executor.");
      it->whole_node = false;
      if (it->groups.empty())
      {
        if (notify && spinning_.load(std::memory_order_acquire)) wake.push_back(*it);
        entries_.erase(it);
      }
      else if (notify && spinning_.load(std::memory_order_acquire))
      {
        wake.push_back(*it);
      }
      generation_.fetch_add(1, std::memory_order_acq_rel);
    }
    for (const auto &weak : node_ptr->lwrcl_callback_groups())
    {
      auto group = weak.lock();
      if (group && group->automatically_add_to_executor_with_node() && !group->lwrcl_owner())
        group->get_associated_with_executor_atomic().store(false);
    }
    node_ptr->get_associated_with_executor_atomic().store(false);
    wake_nodes(wake);
  }

  void Executor::add_callback_group(CallbackGroup::SharedPtr group_ptr, Node::SharedPtr node_ptr, bool notify)
  {
    if (!group_ptr || !node_ptr) throw std::invalid_argument("Error: callback group or node pointer is null.");
    if (!node_ptr->lwrcl_has_callback_group(group_ptr))
      throw std::runtime_error("Callback group does not belong to the given node.");
    if (group_ptr->get_associated_with_executor_atomic().exchange(true))
      throw std::runtime_error("Callback group has already been added to an executor.");
    group_ptr->lwrcl_set_owner(this);
    std::vector<Entry> wake;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto it = std::find_if(entries_.begin(), entries_.end(), [&](const Entry &e) { return e.node == node_ptr; });
      if (it == entries_.end())
      {
        entries_.push_back(Entry{node_ptr, false, {group_ptr}});
      }
      else
      {
        it->groups.push_back(group_ptr);
      }
      generation_.fetch_add(1, std::memory_order_acq_rel);
      if (notify && spinning_.load(std::memory_order_acquire)) wake = entries_;
    }
    wake_nodes(wake);
  }

  void Executor::remove_callback_group(CallbackGroup::SharedPtr group_ptr, bool notify)
  {
    if (!group_ptr) throw std::invalid_argument("Error: callback group pointer is null.");
    std::vector<Entry> wake;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      bool found = false;
      for (auto it = entries_.begin(); it != entries_.end(); ++it)
      {
        auto g = std::find_if(it->groups.begin(), it->groups.end(),
                              [&](const CallbackGroup::WeakPtr &w) { return weak_equals(w, group_ptr.get()); });
        if (g == it->groups.end()) continue;
        it->groups.erase(g);
        found = true;
        if (notify && spinning_.load(std::memory_order_acquire)) wake.push_back(*it);
        if (!it->whole_node && it->groups.empty()) entries_.erase(it);
        break;
      }
      if (!found) throw std::runtime_error("Callback group needs to be associated with this executor.");
      generation_.fetch_add(1, std::memory_order_acq_rel);
    }
    group_ptr->lwrcl_set_owner(nullptr);
    group_ptr->get_associated_with_executor_atomic().store(false);
    wake_nodes(wake);
  }

  std::vector<CallbackGroup::WeakPtr> Executor::get_manually_added_callback_groups()
  {
    std::vector<CallbackGroup::WeakPtr> result;
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto &entry : entries_)
    {
      for (const auto &weak : entry.groups)
      {
        if (!weak.expired()) result.push_back(weak);
      }
    }
    return result;
  }

  std::vector<CallbackGroup::WeakPtr> Executor::get_automatically_added_callback_groups_from_nodes()
  {
    std::vector<CallbackGroup::WeakPtr> result;
    for (const auto &entry : snapshot())
    {
      if (!entry.whole_node || !entry.node) continue;
      for (const auto &weak : entry.node->lwrcl_callback_groups())
      {
        auto group = weak.lock();
        if (group && group->automatically_add_to_executor_with_node() && !group->lwrcl_owner()) result.push_back(weak);
      }
    }
    return result;
  }

  std::vector<CallbackGroup::WeakPtr> Executor::get_all_callback_groups()
  {
    auto result = get_manually_added_callback_groups();
    auto automatic = get_automatically_added_callback_groups_from_nodes();
    result.insert(result.end(), automatic.begin(), automatic.end());
    return result;
  }

  void Executor::cancel()
  {
    cancel_requested_.store(true, std::memory_order_release);
    wake_nodes(snapshot());
  }

  void Executor::clear()
  {
    std::vector<Entry> entries;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      entries.swap(entries_);
      generation_.fetch_add(1, std::memory_order_acq_rel);
    }
    for (const auto &entry : entries)
    {
      for (const auto &weak : entry.groups)
      {
        if (auto group = weak.lock())
        {
          group->lwrcl_set_owner(nullptr);
          group->get_associated_with_executor_atomic().store(false);
        }
      }
      if (entry.whole_node && entry.node)
      {
        for (const auto &weak : entry.node->lwrcl_callback_groups())
        {
          auto group = weak.lock();
          if (group && group->automatically_add_to_executor_with_node() && !group->lwrcl_owner())
            group->get_associated_with_executor_atomic().store(false);
        }
        entry.node->get_associated_with_executor_atomic().store(false);
      }
    }
  }

  bool Executor::dispatch_once(const std::vector<Entry> &entries, bool try_lock)
  {
    bool work = false;
    for (const auto &entry : entries)
    {
      if (!node_usable(entry.node)) continue;
      detail::DispatchScope scope(this, entry.whole_node, try_lock);
      if (entry.node->try_spin_some()) work = true;
    }
    return work;
  }

  void Executor::spin_some(std::chrono::nanoseconds max_duration)
  {
    if (max_duration.count() < 0) throw std::invalid_argument("max_duration must be greater than or equal to 0");
    SpinningScope spinning(*this, "spin_some() called while already spinning");
    if (cancel_requested_.exchange(false, std::memory_order_acq_rel)) return;
    Entry only;
    std::vector<Entry> several;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (entries_.empty()) return;
      // One node: no copy of the list (spin_some() may be called at a high rate).
      if (entries_.size() == 1) only = entries_.front();
      else several = entries_;
    }
    if (only.node)
    {
      if (!node_usable(only.node)) return;
      detail::DispatchScope scope(this, only.whole_node, false);
      only.node->try_spin_some();
      return;
    }
    const auto start = std::chrono::steady_clock::now();
    for (const auto &entry : several)
    {
      if (!node_usable(entry.node)) continue;
      {
        detail::DispatchScope scope(this, entry.whole_node, false);
        entry.node->try_spin_some();
      }
      if (max_duration.count() > 0 && std::chrono::steady_clock::now() - start >= max_duration) return;
    }
  }

  void Executor::spin_all(std::chrono::nanoseconds max_duration)
  {
    if (max_duration.count() < 0) throw std::invalid_argument("max_duration must be greater than or equal to 0");
    SpinningScope spinning(*this, "spin_all() called while already spinning");
    if (cancel_requested_.exchange(false, std::memory_order_acq_rel)) return;
    const auto start = std::chrono::steady_clock::now();
    const auto entries = snapshot();
    while (lwrcl::ok() && !cancel_requested_.load(std::memory_order_acquire))
    {
      if (!dispatch_once(entries, false)) return;
      if (max_duration.count() > 0 && std::chrono::steady_clock::now() - start >= max_duration) return;
    }
    cancel_requested_.store(false, std::memory_order_release);
  }

  void Executor::spin_once(std::chrono::nanoseconds timeout)
  {
    SpinningScope spinning(*this, "spin_once() called while already spinning");
    if (cancel_requested_.exchange(false, std::memory_order_acq_rel)) return;
    spin_once_impl(timeout);
  }

  // Runs what is ready; if nothing was, waits for work on the node's condition variable / wait
  // set (with several nodes on the first one in 1 ms slices) and tries again, until work ran, the
  // timeout passed, cancel() or shutdown.
  void Executor::spin_once_impl(std::chrono::nanoseconds timeout)
  {
    using clock = std::chrono::steady_clock;
    // Negative or longer than a day: no limit (and no time_point overflow).
    const bool unlimited = timeout.count() < 0 || timeout > std::chrono::hours(24);
    const auto deadline = unlimited ? clock::time_point::max() : clock::now() + timeout;
    auto entries = snapshot();
    uint64_t synced = generation();
    while (true)
    {
      if (dispatch_once(entries, false)) return;
      if (!lwrcl::ok() || cancel_requested_.load(std::memory_order_acquire)) return;
      const auto now = clock::now();
      if (now >= deadline) return;
      std::chrono::nanoseconds remaining =
          unlimited ? std::chrono::nanoseconds(std::chrono::milliseconds(100)) : deadline - now;
      const Entry *first = nullptr;
      for (const auto &entry : entries)
      {
        if (node_usable(entry.node))
        {
          first = &entry;
          break;
        }
      }
      if (!first)
      {
        // Nothing to wait on: sleep in short steps so shutdown and new nodes are noticed.
        std::this_thread::sleep_for(std::min<std::chrono::nanoseconds>(remaining, std::chrono::milliseconds(10)));
      }
      else
      {
        if (entries.size() > 1) remaining = std::min<std::chrono::nanoseconds>(remaining, std::chrono::milliseconds(1));
        detail::DispatchScope scope(this, first->whole_node, false);
        first->node->wait_for_work(remaining);
      }
      if (generation() != synced)
      {
        synced = generation();
        entries = snapshot();
      }
    }
  }

  namespace executors
  {
    SingleThreadedExecutor::~SingleThreadedExecutor()
    {
      cancel();
    }

    void SingleThreadedExecutor::spin()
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
        if (entries.size() == 1)
        {
          // The node's own event-driven loop. It returns on cancel(), shutdown, or when nodes or
          // groups are added or removed (notify), and then the list is read again.
          const auto &entry = entries.front();
          if (!node_usable(entry.node)) break;
          detail::DispatchScope scope(this, entry.whole_node, false);
          lwrcl::spin(entry.node);
          continue;
        }
        while (!stopped() && generation() == synced)
        {
          if (dispatch_once(entries, false)) continue;
          const Entry *first = nullptr;
          for (const auto &entry : entries)
          {
            if (node_usable(entry.node))
            {
              first = &entry;
              break;
            }
          }
          if (!first) break;
          detail::DispatchScope scope(this, first->whole_node, false);
          first->node->wait_for_work(std::chrono::milliseconds(1));
        }
      }
      cancel_requested_.store(false, std::memory_order_release);
    }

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
  } // namespace executors
