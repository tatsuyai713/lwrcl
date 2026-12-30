#pragma once

// rclcpp::Client's request futures (FutureAndRequestId, SharedFutureAndRequestId,
// SharedFutureWithRequestAndRequestId) and the pending-request table behind
// remove_pending_request / prune_pending_requests / prune_requests_older_than. Used by the Zenoh
// and Native clients.

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

namespace lwrcl::detail
{
  // rclcpp::detail::FutureAndRequestId: a future plus the request id, used like the future.
  template <typename FutureT>
  struct FutureAndRequestId
  {
    FutureT future;
    int64_t request_id;

    FutureAndRequestId(FutureT impl, int64_t req_id) : future(std::move(impl)), request_id(req_id) {}

    // Deprecated in rclcpp: use .future.
    operator FutureT()
    {
      if constexpr (std::is_copy_constructible_v<FutureT>) return future;
      else return std::move(future);
    }

    decltype(auto) get() { return this->future.get(); }
    bool valid() const noexcept { return this->future.valid(); }
    void wait() const { return this->future.wait(); }
    template <class Rep, class Period>
    std::future_status wait_for(const std::chrono::duration<Rep, Period> &timeout_duration) const
    {
      return this->future.wait_for(timeout_duration);
    }
    template <class Clock, class Duration>
    std::future_status wait_until(const std::chrono::time_point<Clock, Duration> &timeout_time) const
    {
      return this->future.wait_until(timeout_time);
    }

    FutureAndRequestId(FutureAndRequestId &&other) noexcept = default;
    FutureAndRequestId(const FutureAndRequestId &other) = delete;
    FutureAndRequestId &operator=(FutureAndRequestId &&other) noexcept = default;
    FutureAndRequestId &operator=(const FutureAndRequestId &other) = delete;
    ~FutureAndRequestId() = default;
  };

  // Requests sent and not yet answered, by request id. Removing an entry drops its promise: the
  // future then reports std::future_errc::broken_promise, as in rclcpp, and a later response is
  // ignored.
  template <typename Response>
  class PendingRequests
  {
  public:
    using SharedResponse = std::shared_ptr<Response>;
    using Complete = std::function<void(SharedResponse, std::exception_ptr)>;

    void add(int64_t id, Complete complete, size_t limit = 0)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (limit && entries_.size() >= limit) throw std::runtime_error("Too many outstanding requests");
      entries_[id] = Entry{std::move(complete), std::chrono::system_clock::now()};
    }
    // Delivers a response (or an error) to a pending request; false if it is not pending.
    bool complete(int64_t id, SharedResponse response, std::exception_ptr error = nullptr)
    {
      Complete complete;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = entries_.find(id);
        if (it == entries_.end()) return false;
        complete = std::move(it->second.complete);
        entries_.erase(it);
      }
      if (complete) complete(std::move(response), error);
      return true;
    }
    bool remove(int64_t id)
    {
      Complete dropped;
      std::lock_guard<std::mutex> lock(mutex_);
      auto it = entries_.find(id);
      if (it == entries_.end()) return false;
      dropped = std::move(it->second.complete);
      entries_.erase(it);
      return true;
    }
    size_t prune()
    {
      std::map<int64_t, Entry> dropped;
      std::lock_guard<std::mutex> lock(mutex_);
      dropped.swap(entries_);
      return dropped.size();
    }
    template <typename AllocatorT>
    size_t prune_older_than(std::chrono::time_point<std::chrono::system_clock> time_point,
                            std::vector<int64_t, AllocatorT> *pruned)
    {
      std::vector<Complete> dropped;
      std::lock_guard<std::mutex> lock(mutex_);
      size_t count = 0;
      for (auto it = entries_.begin(); it != entries_.end();)
      {
        if (it->second.sent < time_point)
        {
          if (pruned) pruned->push_back(it->first);
          dropped.push_back(std::move(it->second.complete));
          it = entries_.erase(it);
          ++count;
        }
        else
        {
          ++it;
        }
      }
      return count;
    }
    size_t size() const
    {
      std::lock_guard<std::mutex> lock(mutex_);
      return entries_.size();
    }

  private:
    struct Entry
    {
      Complete complete;
      std::chrono::system_clock::time_point sent;
    };
    mutable std::mutex mutex_;
    std::map<int64_t, Entry> entries_;
  };

  // Completion functions for the three async_send_request forms.
  template <typename Response>
  inline typename PendingRequests<Response>::Complete
  complete_promise(std::shared_ptr<std::promise<std::shared_ptr<Response>>> promise)
  {
    return [promise = std::move(promise)](std::shared_ptr<Response> response, std::exception_ptr error) {
      try
      {
        if (error) promise->set_exception(error);
        else promise->set_value(std::move(response));
      }
      catch (...)
      {
      }
    };
  }

  // Runs a user callback given to async_send_request (an exception is reported, not propagated
  // into the middleware thread).
  template <typename Callback, typename Arg>
  inline void run_client_callback(Callback &callback, const Arg &arg)
  {
    try
    {
      callback(arg);
    }
    catch (const std::exception &e)
    {
      std::fprintf(stderr, "Service client callback threw: %s\n", e.what());
    }
    catch (...)
    {
      std::fprintf(stderr, "Service client callback threw an unknown exception\n");
    }
  }
} // namespace lwrcl::detail

// The request-future types and async_send_request overloads of rclcpp::Client<ServiceT>, for a
// client class that defines SharedRequest, SharedResponse and
//   int64_t send_request_impl(SharedRequest, PendingRequests<Response>::Complete)
// (returns the request id; reports failures through the completion).
#define LWRCL_CLIENT_REQUEST_API(ResponseType)                                                                     \
public:                                                                                                            \
  using SharedFuture = std::shared_future<SharedResponse>;                                                          \
  using SharedFutureWithRequest = std::shared_future<std::pair<SharedRequest, SharedResponse>>;                    \
  using Promise = std::promise<SharedResponse>;                                                                    \
  using SharedPromise = std::shared_ptr<Promise>;                                                                  \
  using PromiseWithRequest = std::promise<std::pair<SharedRequest, SharedResponse>>;                               \
  using SharedPromiseWithRequest = std::shared_ptr<PromiseWithRequest>;                                            \
  using Future = std::future<SharedResponse>;                                                                      \
  using CallbackType = std::function<void(SharedFuture)>;                                                          \
  using CallbackWithRequestType = std::function<void(SharedFutureWithRequest)>;                                    \
  struct FutureAndRequestId : ::lwrcl::detail::FutureAndRequestId<std::future<SharedResponse>>                     \
  {                                                                                                                \
    using ::lwrcl::detail::FutureAndRequestId<std::future<SharedResponse>>::FutureAndRequestId;                    \
    /* Deprecated in rclcpp: use .future.share(). */                                                               \
    operator SharedFuture() { return this->future.share(); }                                                       \
    SharedFuture share() noexcept { return this->future.share(); }                                                 \
  };                                                                                                               \
  struct SharedFutureAndRequestId : ::lwrcl::detail::FutureAndRequestId<std::shared_future<SharedResponse>>        \
  {                                                                                                                \
    using ::lwrcl::detail::FutureAndRequestId<std::shared_future<SharedResponse>>::FutureAndRequestId;             \
  };                                                                                                               \
  struct SharedFutureWithRequestAndRequestId                                                                       \
      : ::lwrcl::detail::FutureAndRequestId<std::shared_future<std::pair<SharedRequest, SharedResponse>>>          \
  {                                                                                                                \
    using ::lwrcl::detail::FutureAndRequestId<                                                                     \
        std::shared_future<std::pair<SharedRequest, SharedResponse>>>::FutureAndRequestId;                         \
  };                                                                                                               \
  /* The future of the response (a std::future, usable once, as in rclcpp). */                                     \
  FutureAndRequestId async_send_request(SharedRequest request)                                                     \
  {                                                                                                                \
    auto promise = std::make_shared<Promise>();                                                                    \
    auto future = promise->get_future();                                                                           \
    const int64_t id = send_request_impl(std::move(request), ::lwrcl::detail::complete_promise(promise));          \
    return FutureAndRequestId(std::move(future), id);                                                              \
  }                                                                                                                \
  /* callback(SharedFuture) runs when the response arrives (see the backend for which thread). */                 \
  template <typename CallbackT, typename std::enable_if_t<std::is_invocable_v<CallbackT &, SharedFuture>, int> = 0> \
  SharedFutureAndRequestId async_send_request(SharedRequest request, CallbackT &&cb)                               \
  {                                                                                                                \
    auto promise = std::make_shared<Promise>();                                                                    \
    SharedFuture future = promise->get_future().share();                                                           \
    auto callback = std::make_shared<std::decay_t<CallbackT>>(std::forward<CallbackT>(cb));                        \
    const int64_t id = send_request_impl(                                                                          \
        std::move(request), [promise, future, callback](SharedResponse response, std::exception_ptr error) {      \
          ::lwrcl::detail::complete_promise(promise)(std::move(response), error);                                  \
          ::lwrcl::detail::run_client_callback(*callback, future);                                                 \
        });                                                                                                        \
    return SharedFutureAndRequestId(std::move(future), id);                                                        \
  }                                                                                                                \
  /* callback(SharedFutureWithRequest): the future holds the (request, response) pair. */                          \
  template <typename CallbackT,                                                                                    \
            typename std::enable_if_t<!std::is_invocable_v<CallbackT &, SharedFuture> &&                           \
                                          std::is_invocable_v<CallbackT &, SharedFutureWithRequest>,               \
                                      int> = 0>                                                                    \
  SharedFutureWithRequestAndRequestId async_send_request(SharedRequest request, CallbackT &&cb)                    \
  {                                                                                                                \
    auto promise = std::make_shared<PromiseWithRequest>();                                                         \
    SharedFutureWithRequest future = promise->get_future().share();                                                \
    auto callback = std::make_shared<std::decay_t<CallbackT>>(std::forward<CallbackT>(cb));                        \
    const int64_t id = send_request_impl(                                                                          \
        request, [promise, future, callback, request](SharedResponse response, std::exception_ptr error) {        \
          try                                                                                                      \
          {                                                                                                        \
            if (error) promise->set_exception(error);                                                              \
            else promise->set_value(std::make_pair(request, std::move(response)));                                 \
          }                                                                                                        \
          catch (...)                                                                                              \
          {                                                                                                        \
          }                                                                                                        \
          ::lwrcl::detail::run_client_callback(*callback, future);                                                 \
        });                                                                                                        \
    return SharedFutureWithRequestAndRequestId(std::move(future), id);                                             \
  }                                                                                                                \
  /* Forget a pending request: its future reports broken_promise, a late response is dropped. */                   \
  bool remove_pending_request(int64_t request_id) { return pending_requests_->remove(request_id); }                 \
  bool remove_pending_request(const FutureAndRequestId &future)                                                    \
  {                                                                                                                \
    return remove_pending_request(future.request_id);                                                              \
  }                                                                                                                \
  bool remove_pending_request(const SharedFutureAndRequestId &future)                                              \
  {                                                                                                                \
    return remove_pending_request(future.request_id);                                                              \
  }                                                                                                                \
  bool remove_pending_request(const SharedFutureWithRequestAndRequestId &future)                                   \
  {                                                                                                                \
    return remove_pending_request(future.request_id);                                                              \
  }                                                                                                                \
  size_t prune_pending_requests() { return pending_requests_->prune(); }                                            \
  template <typename AllocatorT = std::allocator<int64_t>>                                                         \
  size_t prune_requests_older_than(std::chrono::time_point<std::chrono::system_clock> time_point,                  \
                                   std::vector<int64_t, AllocatorT> *pruned_requests = nullptr)                    \
  {                                                                                                                \
    return pending_requests_->prune_older_than(time_point, pruned_requests);                                        \
  }                                                                                                                \
                                                                                                                   \
protected:                                                                                                         \
  std::shared_ptr<::lwrcl::detail::PendingRequests<ResponseType>> pending_requests_ =                               \
      std::make_shared<::lwrcl::detail::PendingRequests<ResponseType>>();                                          \
                                                                                                                   \
public:
