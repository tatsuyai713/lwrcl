#pragma once

#include <chrono>
#include <future>
#include <memory>
#include <utility>

#include "clock_time_duration.hpp"

namespace lwrcl
{
  namespace detail
  {
    // A negative wait is unbounded, even when smaller than a nanosecond.
    // Positive overflow must never wrap around into an unbounded wait.
    template <typename Rep, typename Period>
    std::chrono::nanoseconds spin_timeout(std::chrono::duration<Rep, Period> timeout)
    {
      if (timeout < decltype(timeout)::zero()) return std::chrono::nanoseconds(-1);
      try
      {
        return Duration(timeout).to_chrono<std::chrono::nanoseconds>();
      }
      catch (const std::overflow_error &)
      {
        return std::chrono::nanoseconds::max();
      }
    }
  } // namespace detail

  enum FutureReturnCode
  {
    SUCCESS,
    INTERRUPTED,
    TIMEOUT
  };

  class FutureBase
  {
  public:
    virtual ~FutureBase() = default;
    virtual std::future_status wait_for(std::chrono::milliseconds timeout) = 0;

    FutureBase(const FutureBase &) = delete;
    FutureBase &operator=(const FutureBase &) = delete;
    FutureBase(FutureBase &&) = default;
    FutureBase &operator=(FutureBase &&) = default;

  protected:
    FutureBase() = default;
  };

  template <typename T>
  class TypedFuture : public FutureBase
  {
  public:
    explicit TypedFuture(std::shared_future<std::shared_ptr<T>> future)
        : FutureBase(), future_(std::move(future)) {}

    TypedFuture(const TypedFuture &) = delete;
    TypedFuture &operator=(const TypedFuture &) = delete;
    TypedFuture(TypedFuture &&) = default;
    TypedFuture &operator=(TypedFuture &&) = default;

    std::future_status wait_for(std::chrono::milliseconds timeout) override
    {
      return future_.wait_for(timeout);
    }

    std::shared_ptr<T> get() { return future_.get(); }

  private:
    std::shared_future<std::shared_ptr<T>> future_;
  };
} // namespace lwrcl
