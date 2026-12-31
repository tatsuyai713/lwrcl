#pragma once

#if defined(LWRCL_ZENOH_PICO) && defined(__ZEPHYR__)
#include <pthread.h>
#include <cstdlib>

namespace lwrcl
{
  // Zephyr's bare-metal libstdc++ has no std::mutex. Use the same POSIX
  // synchronization as the Pico transport.
  class PlatformMutex
  {
  public:
    PlatformMutex() = default;
    PlatformMutex(const PlatformMutex &) = delete;
    PlatformMutex &operator=(const PlatformMutex &) = delete;
    ~PlatformMutex() { pthread_mutex_destroy(&mutex_); }
    void lock() { if (pthread_mutex_lock(&mutex_)) std::abort(); }
    bool try_lock() { return pthread_mutex_trylock(&mutex_) == 0; }
    void unlock() { if (pthread_mutex_unlock(&mutex_)) std::abort(); }

  private:
    pthread_mutex_t mutex_ = PTHREAD_MUTEX_INITIALIZER;
  };
}
#else
#include <mutex>
namespace lwrcl { using PlatformMutex = std::mutex; }
#endif
