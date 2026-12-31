#pragma once

#include "core/subscription_types.hpp"
#include "memory/linux_buffer.hpp"
#include <atomic>
#include <mutex>
#include <sys/epoll.h>
#include <sys/eventfd.h>

namespace lwrcl::native
{
  class WaitSet
  {
#if defined(__ANDROID__) && __ANDROID_API__ < 21
    // KitKat's bionic has no epoll_create1.
    Fd poll_{checked(::epoll_create(1), "epoll_create")};
#else
    Fd poll_{checked(epoll_create1(EPOLL_CLOEXEC), "epoll_create1")};
#endif
    Fd wake_{checked(eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC), "eventfd")};

    // Until a caller waits or takes the descriptor, spin_some/spin_one
    // consume local work synchronously. Keep their wakeups in memory and
    // transfer any pending notification to eventfd on first observation.
    mutable std::mutex activation_mutex_;
    mutable std::atomic<bool> active_{false};
    mutable bool pending_ = false;

    void signal() const
    {
      uint64_t one = 1;
      while (write(wake_.get(), &one, sizeof(one)) < 0 && errno == EINTR) {}
    }

    void activate() const
    {
      if (active_.load(std::memory_order_acquire)) return;
      std::lock_guard<std::mutex> lock(activation_mutex_);
      if (active_.load(std::memory_order_relaxed)) return;
      if (pending_) signal();
      active_.store(true, std::memory_order_release);
    }

    bool update_pending(bool pending) const
    {
      if (active_.load(std::memory_order_acquire)) return false;
      std::lock_guard<std::mutex> lock(activation_mutex_);
      if (active_.load(std::memory_order_relaxed)) return false;
      pending_ = pending;
      return true;
    }

  public:
    WaitSet(WaitSet &&other) noexcept
        : poll_(std::move(other.poll_)), wake_(std::move(other.wake_)),
          active_(other.active_.load()), pending_(other.pending_) {}

    WaitSet()
    {
#if defined(__ANDROID__) && __ANDROID_API__ < 21
      checked(fcntl(poll_.get(), F_SETFD, FD_CLOEXEC), "cloexec");
#endif
      add(wake_.get());
    }
    int descriptor() const
    {
      activate();
      return poll_.get();
    }
    void add(int fd)
    {
      epoll_event event{};
      event.events = EPOLLIN;
      event.data.fd = fd;
      checked(epoll_ctl(poll_.get(), EPOLL_CTL_ADD, fd, &event), "epoll_ctl");
    }
    void notify() const
    {
      if (!update_pending(true)) signal();
    }
    void drain() const
    {
      if (update_pending(false)) return;
      uint64_t count;
      while (read(wake_.get(), &count, sizeof(count)) < 0 && errno == EINTR) {}
    }
    WaitResult wait(std::chrono::milliseconds timeout = std::chrono::milliseconds(-1),
                    bool *wake_only = nullptr, bool *wake_ready = nullptr) const
    {
      activate();
      // A second slot distinguishes a local wake from a simultaneous IPC
      // notification. Level-triggered sockets stay ready until drained.
      epoll_event events[2]{};
      int n;
      do
      {
        n = epoll_wait(poll_.get(), events, 2, timeout.count() < 0 ? -1 :
                       std::min<int64_t>(timeout.count(), INT32_MAX));
      } while (n < 0 && errno == EINTR);
      if (wake_only) *wake_only = n == 1 && events[0].data.fd == wake_.get();
      if (wake_ready)
        *wake_ready = (n > 0 && events[0].data.fd == wake_.get()) ||
                      (n > 1 && events[1].data.fd == wake_.get());
      return WaitResult(n < 0 ? WaitResultKind::Error :
                        n ? WaitResultKind::Ready : WaitResultKind::Timeout);
    }
  };
} // namespace lwrcl::native
