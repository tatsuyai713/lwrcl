#pragma once

#include "core/subscription_types.hpp"
#include "memory/linux_buffer.hpp"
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

  public:
    WaitSet()
    {
#if defined(__ANDROID__) && __ANDROID_API__ < 21
      checked(fcntl(poll_.get(), F_SETFD, FD_CLOEXEC), "cloexec");
#endif
      add(wake_.get());
    }
    int descriptor() const { return poll_.get(); }
    void add(int fd)
    {
      epoll_event event{};
      event.events = EPOLLIN;
      event.data.fd = fd;
      checked(epoll_ctl(poll_.get(), EPOLL_CTL_ADD, fd, &event), "epoll_ctl");
    }
    void notify() const
    {
      uint64_t one = 1;
      while (write(wake_.get(), &one, sizeof(one)) < 0 && errno == EINTR) {}
    }
    void drain() const
    {
      uint64_t count;
      while (read(wake_.get(), &count, sizeof(count)) < 0 && errno == EINTR) {}
    }
    WaitResult wait(std::chrono::milliseconds timeout = std::chrono::milliseconds(-1),
                    bool *wake_only = nullptr) const
    {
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
      return WaitResult(n < 0 ? WaitResultKind::Error :
                        n ? WaitResultKind::Ready : WaitResultKind::Timeout);
    }
  };
} // namespace lwrcl::native
