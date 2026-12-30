  namespace detail
  {
    template <class Ready, class Duration>
    FutureReturnCode spin_until_ready(const std::shared_ptr<Node> &node, Ready ready, const Duration &timeout)
    {
      const auto timeout_ns = detail::spin_timeout(timeout);
      const auto poll_interval = std::chrono::nanoseconds(std::chrono::milliseconds(1));
      const auto start = std::chrono::steady_clock::now();
      if (ready()) return SUCCESS;
      while (ok() && (!node || !node->closed_.load()))
      {
        // Even a zero timeout allows one nonblocking dispatch, as in rclcpp.
#ifdef LWRCL_HAS_EXECUTOR_BASE
        // Recheck the future and deadline between callbacks, just like Executor::spin_once.
        const bool dispatched = node && node->try_spin_one();
#else
        if (node) node->try_spin_some();
#endif
        if (ready()) return SUCCESS;
        auto wait = poll_interval;
        if (timeout_ns.count() >= 0)
        {
          const auto elapsed = std::chrono::steady_clock::now() - start;
          if (elapsed >= timeout_ns) return TIMEOUT;
          wait = std::min<std::chrono::nanoseconds>(wait, timeout_ns - elapsed);
        }
#ifdef LWRCL_HAS_EXECUTOR_BASE
        if (dispatched) continue;
#endif
        std::this_thread::sleep_for(wait);
        if (ready()) return SUCCESS;
        if (timeout_ns.count() >= 0 && std::chrono::steady_clock::now() - start >= timeout_ns) return TIMEOUT;
      }
      return INTERRUPTED;
    }
  } // namespace detail

  template <typename DurationT = std::chrono::nanoseconds>
  FutureReturnCode spin_until_future_complete(
      std::shared_ptr<Node> node, std::shared_ptr<FutureBase> future,
      const DurationT &timeout = std::chrono::nanoseconds(-1))
  {
    if (!future) return INTERRUPTED;
    return detail::spin_until_ready(node, [&] {
      return future->wait_for(std::chrono::milliseconds(0)) == std::future_status::ready;
    }, timeout);
  }

  template <typename ResponseT, typename DurationT = std::chrono::nanoseconds>
  FutureReturnCode spin_until_future_complete(
      std::shared_ptr<Node> node, const std::shared_future<ResponseT> &future,
      const DurationT &timeout = std::chrono::nanoseconds(-1))
  {
    if (!future.valid()) return INTERRUPTED;
    return detail::spin_until_ready(node, [&] {
      return future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready;
    }, timeout);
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
    return detail::spin_until_ready(node, [&] {
      return future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready;
    }, timeout);
  }
