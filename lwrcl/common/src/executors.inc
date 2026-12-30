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
      dispatch_cache_.reset();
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
      dispatch_cache_.reset();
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
      dispatch_cache_.reset();
      generation_.fetch_add(1, std::memory_order_acq_rel);
      if (notify && spinning_.load(std::memory_order_acquire)) wake = entries_;
    }
    wake_nodes(wake);
  }

  void Executor::remove_callback_group(CallbackGroup::SharedPtr group_ptr, bool notify)
  {
    if (!group_ptr) throw std::invalid_argument("Error: callback group pointer is null.");
    // The last group can own the last reference indirectly through this
    // entry. A node destructor may call back into the executor.
    Node::SharedPtr removed;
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
        if (!it->whole_node && it->groups.empty())
        {
          removed = std::move(it->node);
          entries_.erase(it);
        }
        break;
      }
      if (!found) throw std::runtime_error("Callback group needs to be associated with this executor.");
      dispatch_cache_.reset();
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
      dispatch_cache_.reset();
      generation_.fetch_add(1, std::memory_order_acq_rel);
    }
    if (spinning_.load(std::memory_order_acquire)) wake_nodes(entries);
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

  bool Executor::dispatch_once(const std::vector<Entry> &entries, uint64_t synced)
  {
    bool work = false;
    for (const auto &entry : entries)
    {
      if (generation() != synced || cancel_requested_.load(std::memory_order_acquire) || !lwrcl::ok()) break;
      if (!node_usable(entry.node)) continue;
      detail::DispatchScope scope(this, entry.whole_node, false);
      if (entry.node->try_spin_some()) work = true;
    }
    return work;
  }

  void Executor::spin_some(std::chrono::nanoseconds max_duration)
  {
    if (max_duration.count() < 0) throw std::invalid_argument("max_duration must be greater than or equal to 0");
    SpinningScope spinning(*this, "spin_some() called while already spinning");
    if (cancel_requested_.exchange(false, std::memory_order_acq_rel)) return;
    const uint64_t synced = generation();
    // Group ownership is checked by DispatchScope. The registration
    // vectors can stay in entries_, even for manually added groups.
    const bool timed = max_duration.count() > 0;
    const auto start = timed ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
    core::visit_nodes(mutex_, entries_, dispatch_cache_,
      [](const Entry &entry) { return Target{entry.node, entry.whole_node}; },
      [&](const Target &entry) {
        if (cancel_requested_.load(std::memory_order_acquire) || !lwrcl::ok()) return false;
        if (!node_usable(entry.node)) return true;
        // A callback may add/remove an unrelated node on every pass.
        // Skip removed targets without starving the rest of the snapshot.
        if (generation() != synced)
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (entries_.empty()) return false;
          if (std::none_of(entries_.begin(), entries_.end(), [&](const Entry &current) {
                return current.node == entry.node && current.whole_node == entry.whole_node;
              })) return true;
        }
        detail::DispatchScope scope(this, entry.whole_node, false);
        entry.node->try_spin_some();
        return !timed || std::chrono::steady_clock::now() - start < max_duration;
      });
  }

  void Executor::spin_all(std::chrono::nanoseconds max_duration)
  {
    if (max_duration.count() < 0) throw std::invalid_argument("max_duration must be greater than or equal to 0");
    SpinningScope spinning(*this, "spin_all() called while already spinning");
    if (cancel_requested_.exchange(false, std::memory_order_acq_rel)) return;
    const auto start = std::chrono::steady_clock::now();
    uint64_t synced = generation();
    auto entries = snapshot();
    while (lwrcl::ok() && !cancel_requested_.load(std::memory_order_acquire))
    {
      if (generation() != synced)
      {
        synced = generation();
        entries = snapshot();
      }
      if (!dispatch_once(entries, synced)) return;
      if (max_duration.count() > 0 && std::chrono::steady_clock::now() - start >= max_duration) return;
    }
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
    const auto start = clock::now();
    uint64_t synced = generation();
    auto entries = snapshot();
    while (true)
    {
      if (!lwrcl::ok() || cancel_requested_.load(std::memory_order_acquire)) return;
      const bool ran = core::dispatch_one(next_node_, entries.size(), [&](size_t index) {
        if (generation() != synced || cancel_requested_.load(std::memory_order_acquire) || !lwrcl::ok()) return false;
        const auto &entry = entries[index];
        if (!node_usable(entry.node)) return false;
        detail::DispatchScope scope(this, entry.whole_node, false);
        return entry.node->try_spin_one();
      });
      if (ran) return;
      if (generation() != synced)
      {
        synced = generation();
        entries = snapshot();
      }
      if (!lwrcl::ok() || cancel_requested_.load(std::memory_order_acquire)) return;
      // Bound the wait even for finite timeouts if cancel races with entering the wait.
      auto remaining = std::chrono::nanoseconds(std::chrono::milliseconds(100));
      if (timeout.count() >= 0)
      {
        const auto elapsed = clock::now() - start;
        if (elapsed >= timeout) return;
        remaining = std::min<std::chrono::nanoseconds>(remaining, timeout - elapsed);
      }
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
        // Node::spin resets its stop flag on entry and can lose a concurrent cancel()
        // or change of membership. Keep the executor in control, even with one node.
        const auto wait = std::chrono::milliseconds(entries.size() == 1 ? 100 : 1);
        while (!stopped() && generation() == synced)
        {
          if (dispatch_once(entries, synced)) continue;
          if (stopped() || generation() != synced) break;
          const Entry *first = nullptr;
          for (const auto &entry : entries)
          {
            if (node_usable(entry.node))
            {
              first = &entry;
              break;
            }
          }
          if (!first) return;
          detail::DispatchScope scope(this, first->whole_node, false);
          first->node->wait_for_work(wait);
        }
      }
    }

#include "group_multi_executor.inc"
  } // namespace executors
