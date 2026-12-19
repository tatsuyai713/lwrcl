  template <typename DurationT = std::chrono::nanoseconds>
  FutureReturnCode spin_until_future_complete(
      std::shared_ptr<lwrcl::Node> node,
      std::shared_ptr<FutureBase> future,
      const DurationT &timeout = std::chrono::nanoseconds(-1))
  {
    if (!future) return INTERRUPTED;
    const auto timeout_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(timeout);
    const auto poll_interval = std::chrono::milliseconds(1);
    if (timeout_ns.count() < 0)
    {
      while (ok() && (!node || !node->closed_.load()))
      {
        if (future->wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) return SUCCESS;
        if (node) node->try_spin_some();
        std::this_thread::sleep_for(poll_interval);
      }
      return INTERRUPTED;
    }

    const auto deadline = std::chrono::steady_clock::now() + timeout_ns;
    while (true)
    {
      if (future->wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) return SUCCESS;
      if (!ok() || (node && node->closed_.load())) return INTERRUPTED;
      auto now = std::chrono::steady_clock::now();
      if (now >= deadline) return TIMEOUT;
      if (node) node->try_spin_some();
      if (future->wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) return SUCCESS;
      now = std::chrono::steady_clock::now();
      if (now >= deadline) return TIMEOUT;
      auto remaining = deadline - now;
      std::this_thread::sleep_for(remaining < poll_interval ? remaining : poll_interval);
    }
  }

  // Any future-like object with wait_for(): std::future, std::shared_future and the request
  // futures of Client<T> (FutureAndRequestId, ...).
  template <typename FutureT, typename DurationT = std::chrono::nanoseconds,
            typename = decltype(std::declval<const FutureT &>().wait_for(std::chrono::seconds(0)))>
  FutureReturnCode spin_until_future_complete(
      std::shared_ptr<lwrcl::Node> node,
      const FutureT &future,
      const DurationT &timeout = std::chrono::nanoseconds(-1))
  {
    const auto timeout_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(timeout);
    const auto poll_interval = std::chrono::milliseconds(1);
    if (timeout_ns.count() < 0)
    {
      while (ok() && (!node || !node->closed_.load()))
      {
        if (future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) return SUCCESS;
        if (node) node->try_spin_some();
        std::this_thread::sleep_for(poll_interval);
      }
      return INTERRUPTED;
    }

    const auto deadline = std::chrono::steady_clock::now() + timeout_ns;
    while (true)
    {
      if (future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) return SUCCESS;
      if (!ok() || (node && node->closed_.load())) return INTERRUPTED;
      auto now = std::chrono::steady_clock::now();
      if (now >= deadline) return TIMEOUT;
      if (node) node->try_spin_some();
      if (future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) return SUCCESS;
      now = std::chrono::steady_clock::now();
      if (now >= deadline) return TIMEOUT;
      auto remaining = deadline - now;
      std::this_thread::sleep_for(remaining < poll_interval ? remaining : poll_interval);
    }
  }
