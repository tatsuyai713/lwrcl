#pragma once

#include "memory/linux_buffer.hpp"
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>

namespace lwrcl::native
{
  // One fresh, never-published mapping per domain. Sealed buffers are
  // immutable and cannot be recycled while peers may still hold them.
  class LoanReserve
  {
    std::mutex mutex_;
    std::condition_variable changed_;
    std::thread worker_;
    std::unique_ptr<SharedLoan> ready_;
    size_t size_ = 0;
    bool requested_ = false;
    bool preparing_ = false;
    bool stop_ = false;

    void prepare()
    {
      std::unique_lock<std::mutex> lock(mutex_);
      for (;;)
      {
        auto pending = [this] { return stop_ || requested_; };
        if (ready_ && !changed_.wait_for(lock, std::chrono::seconds(1), pending))
          ready_.reset(); // Release idle pages and descriptor between streams.
        changed_.wait(lock, pending);
        if (stop_) return;
        requested_ = false;
        preparing_ = true;
        const auto size = size_;
        lock.unlock();
        std::unique_ptr<SharedLoan> next;
        try { next = std::make_unique<SharedLoan>(size); }
        catch (const std::exception &) { /* Speculative allocation may fail. */ }
        lock.lock();
        preparing_ = false;
        if (stop_) return;
        if (size == size_) ready_ = std::move(next);
      }
    }

  public:
    ~LoanReserve()
    {
      if (!worker_.joinable()) return;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
      }
      changed_.notify_one();
      worker_.join();
    }

    // Don't wait for a page fault or allocate speculatively on a one-off
    // send. A burst, a size change or a resource limit uses the normal path.
    std::unique_ptr<SharedLoan> borrow(size_t size)
    {
      if (size < 65536 || size > 8 * 1024 * 1024) return {};
      std::lock_guard<std::mutex> lock(mutex_);
      if (size_ == size) return std::move(ready_);
      return {};
    }

    // Schedule only after a second send of the same size. Never discard
    // an unused, matching loan when multiple publishers finish together.
    void refill(size_t size)
    {
      if (size < 65536 || size > 8 * 1024 * 1024) return;
      std::unique_lock<std::mutex> lock(mutex_);
      if (size != size_)
      {
        requested_ = false; // Cancel pending work for the previous size.
        size_ = size;
        ready_.reset();
        return;
      }
      if (preparing_ || requested_ || ready_) return;
      if (!worker_.joinable())
      {
        try { worker_ = std::thread(&LoanReserve::prepare, this); }
        catch (const std::exception &) { return; } // Thread creation or allocation failed.
      }
      requested_ = true;
      lock.unlock();
      changed_.notify_one();
    }
  };
}
