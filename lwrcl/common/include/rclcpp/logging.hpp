#pragma once

#include <atomic>
#include <limits>
#include <sstream>
#include <type_traits>
#include "rclcpp/logger.hpp"
#include "rclcpp/clock.hpp"

namespace rclcpp
{
  namespace detail
  {
    // A clock that went backwards (simulation reset, system time step) logs at once and restarts
    // the period from the new time, instead of staying silent until it catches up.
    inline bool should_log_throttled(std::atomic<int64_t> &last_ns, int64_t now_ns, int64_t period_ms)
    {
      int64_t prev = last_ns.load(std::memory_order_relaxed);
      while (true)
      {
        // Unsigned subtraction spans the full signed clock range. Convert the elapsed
        // time to milliseconds so even the longest requested period cannot overflow.
        if (period_ms > 0 && prev != std::numeric_limits<int64_t>::min() && now_ns >= prev &&
            (static_cast<uint64_t>(now_ns) - static_cast<uint64_t>(prev)) / 1000000u <
                static_cast<uint64_t>(period_ms))
        {
          return false;
        }
        if (last_ns.compare_exchange_weak(prev, now_ns, std::memory_order_relaxed))
        {
          return true;
        }
      }
    }

    inline int64_t clock_now_ns(const Clock &clock)
    {
      return clock.now().nanoseconds();
    }

    inline int64_t clock_now_ns(const Clock *clock)
    {
      return clock ? clock->now().nanoseconds() : Clock(Clock::ClockType::STEADY_TIME).now().nanoseconds();
    }

    // Otherwise the generic fallback wins overload resolution for a non-const Clock*.
    inline int64_t clock_now_ns(Clock *clock)
    {
      return clock_now_ns(static_cast<const Clock *>(clock));
    }

    inline int64_t clock_now_ns(const std::shared_ptr<Clock> &clock)
    {
      return clock_now_ns(clock.get());
    }

    inline int64_t clock_now_ns(const std::shared_ptr<const Clock> &clock)
    {
      return clock_now_ns(clock.get());
    }

    template <typename T>
    inline int64_t clock_now_ns(const T &)
    {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(
                 std::chrono::steady_clock::now().time_since_epoch())
          .count();
    }
  } // namespace detail
} // namespace rclcpp

// ---------------------------------------------------------------------------------------------
// Logging macros: every variant of rclcpp/logging.hpp. As rclcpp, the first argument must be an
// rclcpp::Logger, messages below the logger's level are skipped without evaluating the arguments
// (INFO by default; set_level(), --ros-args --log-level [name:=]level or LWRCL_LOG_LEVEL),
// THROTTLE durations are milliseconds, and printf-style arguments are checked: passing a
// std::string where "%s" expects a C string is a compile error.
// ---------------------------------------------------------------------------------------------
#define _LWRCL_CHECK_LOGGER(logger)                                                        \
  static_assert(::std::is_convertible<decltype(logger), ::rclcpp::Logger>::value,          \
                "First argument to logging macros must be an rclcpp::Logger")

// condition_before / condition_after wrap the call, like RCUTILS_LOG_COND_NAMED.
#define _LWRCL_LOG_COND(level, logger, condition_before, condition_after, ...)             \
  do                                                                                        \
  {                                                                                         \
    _LWRCL_CHECK_LOGGER(logger);                                                            \
    const ::rclcpp::Logger _lwrcl_logger_ = (logger);                                       \
    if (_lwrcl_logger_.is_enabled_for(level))                                               \
    {                                                                                       \
      condition_before (void)sizeof(::lwrcl::detail::check_printf_arguments(__VA_ARGS__));  \
      _lwrcl_logger_.log((level), __VA_ARGS__);                                             \
      condition_after                                                                       \
    }                                                                                       \
  } while (0)

#define _LWRCL_STREAM_COND(level, logger, condition_before, condition_after, stream_arg)   \
  do                                                                                        \
  {                                                                                         \
    _LWRCL_CHECK_LOGGER(logger);                                                            \
    const ::rclcpp::Logger _lwrcl_logger_ = (logger);                                       \
    if (_lwrcl_logger_.is_enabled_for(level))                                               \
    {                                                                                       \
      condition_before std::stringstream _lwrcl_ss_;                                        \
      _lwrcl_ss_ << stream_arg;                                                             \
      _lwrcl_logger_.log((level), "%s", _lwrcl_ss_.str().c_str());                          \
      condition_after                                                                       \
    }                                                                                       \
  } while (0)

#define _LWRCL_NO_COND
#define _LWRCL_COND_ONCE_BEFORE                                          \
  {                                                                      \
    static std::atomic<bool> _lwrcl_once_{false};                        \
    if (!_lwrcl_once_.exchange(true, std::memory_order_relaxed))         \
    {
#define _LWRCL_COND_EXPRESSION_BEFORE(expression) \
  if (expression)                                 \
  {
#define _LWRCL_COND_FUNCTION_BEFORE(function) \
  if ((*function)())                          \
  {
#define _LWRCL_COND_SKIPFIRST_BEFORE                                     \
  {                                                                      \
    static std::atomic<bool> _lwrcl_seen_{false};                        \
    if (_lwrcl_seen_.exchange(true, std::memory_order_relaxed))          \
    {
#define _LWRCL_COND_THROTTLE_BEFORE(clock, duration)                                      \
  {                                                                                        \
    static std::atomic<int64_t> _lwrcl_last_ns_{std::numeric_limits<int64_t>::min()};      \
    if (::rclcpp::detail::should_log_throttled(                                            \
            _lwrcl_last_ns_, ::rclcpp::detail::clock_now_ns(clock), static_cast<int64_t>(duration))) \
    {
#define _LWRCL_COND_SKIPFIRST_THROTTLE_BEFORE(clock, duration) \
  _LWRCL_COND_THROTTLE_BEFORE(clock, duration)                 \
  _LWRCL_COND_SKIPFIRST_BEFORE
#define _LWRCL_COND_END \
  }                     \
  }
#define _LWRCL_COND_END1 }
#define _LWRCL_COND_END2 \
  }                      \
  }                      \
  }                      \
  }

// RCLCPP_DEBUG*
#define RCLCPP_DEBUG(logger, ...) _LWRCL_LOG_COND(::lwrcl::DEBUG, logger, _LWRCL_NO_COND, _LWRCL_NO_COND, __VA_ARGS__)
#define RCLCPP_DEBUG_ONCE(logger, ...) _LWRCL_LOG_COND(::lwrcl::DEBUG, logger, _LWRCL_COND_ONCE_BEFORE, _LWRCL_COND_END, __VA_ARGS__)
#define RCLCPP_DEBUG_EXPRESSION(logger, expression, ...) _LWRCL_LOG_COND(::lwrcl::DEBUG, logger, _LWRCL_COND_EXPRESSION_BEFORE(expression), _LWRCL_COND_END1, __VA_ARGS__)
#define RCLCPP_DEBUG_FUNCTION(logger, function, ...) _LWRCL_LOG_COND(::lwrcl::DEBUG, logger, _LWRCL_COND_FUNCTION_BEFORE(function), _LWRCL_COND_END1, __VA_ARGS__)
#define RCLCPP_DEBUG_SKIPFIRST(logger, ...) _LWRCL_LOG_COND(::lwrcl::DEBUG, logger, _LWRCL_COND_SKIPFIRST_BEFORE, _LWRCL_COND_END, __VA_ARGS__)
#define RCLCPP_DEBUG_THROTTLE(logger, clock, duration, ...) _LWRCL_LOG_COND(::lwrcl::DEBUG, logger, _LWRCL_COND_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END, __VA_ARGS__)
#define RCLCPP_DEBUG_SKIPFIRST_THROTTLE(logger, clock, duration, ...) _LWRCL_LOG_COND(::lwrcl::DEBUG, logger, _LWRCL_COND_SKIPFIRST_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END2, __VA_ARGS__)
#define RCLCPP_DEBUG_STREAM(logger, stream_arg) _LWRCL_STREAM_COND(::lwrcl::DEBUG, logger, _LWRCL_NO_COND, _LWRCL_NO_COND, stream_arg)
#define RCLCPP_DEBUG_STREAM_ONCE(logger, stream_arg) _LWRCL_STREAM_COND(::lwrcl::DEBUG, logger, _LWRCL_COND_ONCE_BEFORE, _LWRCL_COND_END, stream_arg)
#define RCLCPP_DEBUG_STREAM_EXPRESSION(logger, expression, stream_arg) _LWRCL_STREAM_COND(::lwrcl::DEBUG, logger, _LWRCL_COND_EXPRESSION_BEFORE(expression), _LWRCL_COND_END1, stream_arg)
#define RCLCPP_DEBUG_STREAM_FUNCTION(logger, function, stream_arg) _LWRCL_STREAM_COND(::lwrcl::DEBUG, logger, _LWRCL_COND_FUNCTION_BEFORE(function), _LWRCL_COND_END1, stream_arg)
#define RCLCPP_DEBUG_STREAM_SKIPFIRST(logger, stream_arg) _LWRCL_STREAM_COND(::lwrcl::DEBUG, logger, _LWRCL_COND_SKIPFIRST_BEFORE, _LWRCL_COND_END, stream_arg)
#define RCLCPP_DEBUG_STREAM_THROTTLE(logger, clock, duration, stream_arg) _LWRCL_STREAM_COND(::lwrcl::DEBUG, logger, _LWRCL_COND_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END, stream_arg)
#define RCLCPP_DEBUG_STREAM_SKIPFIRST_THROTTLE(logger, clock, duration, stream_arg) _LWRCL_STREAM_COND(::lwrcl::DEBUG, logger, _LWRCL_COND_SKIPFIRST_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END2, stream_arg)

// RCLCPP_INFO*
#define RCLCPP_INFO(logger, ...) _LWRCL_LOG_COND(::lwrcl::INFO, logger, _LWRCL_NO_COND, _LWRCL_NO_COND, __VA_ARGS__)
#define RCLCPP_INFO_ONCE(logger, ...) _LWRCL_LOG_COND(::lwrcl::INFO, logger, _LWRCL_COND_ONCE_BEFORE, _LWRCL_COND_END, __VA_ARGS__)
#define RCLCPP_INFO_EXPRESSION(logger, expression, ...) _LWRCL_LOG_COND(::lwrcl::INFO, logger, _LWRCL_COND_EXPRESSION_BEFORE(expression), _LWRCL_COND_END1, __VA_ARGS__)
#define RCLCPP_INFO_FUNCTION(logger, function, ...) _LWRCL_LOG_COND(::lwrcl::INFO, logger, _LWRCL_COND_FUNCTION_BEFORE(function), _LWRCL_COND_END1, __VA_ARGS__)
#define RCLCPP_INFO_SKIPFIRST(logger, ...) _LWRCL_LOG_COND(::lwrcl::INFO, logger, _LWRCL_COND_SKIPFIRST_BEFORE, _LWRCL_COND_END, __VA_ARGS__)
#define RCLCPP_INFO_THROTTLE(logger, clock, duration, ...) _LWRCL_LOG_COND(::lwrcl::INFO, logger, _LWRCL_COND_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END, __VA_ARGS__)
#define RCLCPP_INFO_SKIPFIRST_THROTTLE(logger, clock, duration, ...) _LWRCL_LOG_COND(::lwrcl::INFO, logger, _LWRCL_COND_SKIPFIRST_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END2, __VA_ARGS__)
#define RCLCPP_INFO_STREAM(logger, stream_arg) _LWRCL_STREAM_COND(::lwrcl::INFO, logger, _LWRCL_NO_COND, _LWRCL_NO_COND, stream_arg)
#define RCLCPP_INFO_STREAM_ONCE(logger, stream_arg) _LWRCL_STREAM_COND(::lwrcl::INFO, logger, _LWRCL_COND_ONCE_BEFORE, _LWRCL_COND_END, stream_arg)
#define RCLCPP_INFO_STREAM_EXPRESSION(logger, expression, stream_arg) _LWRCL_STREAM_COND(::lwrcl::INFO, logger, _LWRCL_COND_EXPRESSION_BEFORE(expression), _LWRCL_COND_END1, stream_arg)
#define RCLCPP_INFO_STREAM_FUNCTION(logger, function, stream_arg) _LWRCL_STREAM_COND(::lwrcl::INFO, logger, _LWRCL_COND_FUNCTION_BEFORE(function), _LWRCL_COND_END1, stream_arg)
#define RCLCPP_INFO_STREAM_SKIPFIRST(logger, stream_arg) _LWRCL_STREAM_COND(::lwrcl::INFO, logger, _LWRCL_COND_SKIPFIRST_BEFORE, _LWRCL_COND_END, stream_arg)
#define RCLCPP_INFO_STREAM_THROTTLE(logger, clock, duration, stream_arg) _LWRCL_STREAM_COND(::lwrcl::INFO, logger, _LWRCL_COND_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END, stream_arg)
#define RCLCPP_INFO_STREAM_SKIPFIRST_THROTTLE(logger, clock, duration, stream_arg) _LWRCL_STREAM_COND(::lwrcl::INFO, logger, _LWRCL_COND_SKIPFIRST_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END2, stream_arg)

// RCLCPP_WARN*
#define RCLCPP_WARN(logger, ...) _LWRCL_LOG_COND(::lwrcl::WARN, logger, _LWRCL_NO_COND, _LWRCL_NO_COND, __VA_ARGS__)
#define RCLCPP_WARN_ONCE(logger, ...) _LWRCL_LOG_COND(::lwrcl::WARN, logger, _LWRCL_COND_ONCE_BEFORE, _LWRCL_COND_END, __VA_ARGS__)
#define RCLCPP_WARN_EXPRESSION(logger, expression, ...) _LWRCL_LOG_COND(::lwrcl::WARN, logger, _LWRCL_COND_EXPRESSION_BEFORE(expression), _LWRCL_COND_END1, __VA_ARGS__)
#define RCLCPP_WARN_FUNCTION(logger, function, ...) _LWRCL_LOG_COND(::lwrcl::WARN, logger, _LWRCL_COND_FUNCTION_BEFORE(function), _LWRCL_COND_END1, __VA_ARGS__)
#define RCLCPP_WARN_SKIPFIRST(logger, ...) _LWRCL_LOG_COND(::lwrcl::WARN, logger, _LWRCL_COND_SKIPFIRST_BEFORE, _LWRCL_COND_END, __VA_ARGS__)
#define RCLCPP_WARN_THROTTLE(logger, clock, duration, ...) _LWRCL_LOG_COND(::lwrcl::WARN, logger, _LWRCL_COND_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END, __VA_ARGS__)
#define RCLCPP_WARN_SKIPFIRST_THROTTLE(logger, clock, duration, ...) _LWRCL_LOG_COND(::lwrcl::WARN, logger, _LWRCL_COND_SKIPFIRST_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END2, __VA_ARGS__)
#define RCLCPP_WARN_STREAM(logger, stream_arg) _LWRCL_STREAM_COND(::lwrcl::WARN, logger, _LWRCL_NO_COND, _LWRCL_NO_COND, stream_arg)
#define RCLCPP_WARN_STREAM_ONCE(logger, stream_arg) _LWRCL_STREAM_COND(::lwrcl::WARN, logger, _LWRCL_COND_ONCE_BEFORE, _LWRCL_COND_END, stream_arg)
#define RCLCPP_WARN_STREAM_EXPRESSION(logger, expression, stream_arg) _LWRCL_STREAM_COND(::lwrcl::WARN, logger, _LWRCL_COND_EXPRESSION_BEFORE(expression), _LWRCL_COND_END1, stream_arg)
#define RCLCPP_WARN_STREAM_FUNCTION(logger, function, stream_arg) _LWRCL_STREAM_COND(::lwrcl::WARN, logger, _LWRCL_COND_FUNCTION_BEFORE(function), _LWRCL_COND_END1, stream_arg)
#define RCLCPP_WARN_STREAM_SKIPFIRST(logger, stream_arg) _LWRCL_STREAM_COND(::lwrcl::WARN, logger, _LWRCL_COND_SKIPFIRST_BEFORE, _LWRCL_COND_END, stream_arg)
#define RCLCPP_WARN_STREAM_THROTTLE(logger, clock, duration, stream_arg) _LWRCL_STREAM_COND(::lwrcl::WARN, logger, _LWRCL_COND_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END, stream_arg)
#define RCLCPP_WARN_STREAM_SKIPFIRST_THROTTLE(logger, clock, duration, stream_arg) _LWRCL_STREAM_COND(::lwrcl::WARN, logger, _LWRCL_COND_SKIPFIRST_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END2, stream_arg)

// RCLCPP_ERROR*
#define RCLCPP_ERROR(logger, ...) _LWRCL_LOG_COND(::lwrcl::ERROR, logger, _LWRCL_NO_COND, _LWRCL_NO_COND, __VA_ARGS__)
#define RCLCPP_ERROR_ONCE(logger, ...) _LWRCL_LOG_COND(::lwrcl::ERROR, logger, _LWRCL_COND_ONCE_BEFORE, _LWRCL_COND_END, __VA_ARGS__)
#define RCLCPP_ERROR_EXPRESSION(logger, expression, ...) _LWRCL_LOG_COND(::lwrcl::ERROR, logger, _LWRCL_COND_EXPRESSION_BEFORE(expression), _LWRCL_COND_END1, __VA_ARGS__)
#define RCLCPP_ERROR_FUNCTION(logger, function, ...) _LWRCL_LOG_COND(::lwrcl::ERROR, logger, _LWRCL_COND_FUNCTION_BEFORE(function), _LWRCL_COND_END1, __VA_ARGS__)
#define RCLCPP_ERROR_SKIPFIRST(logger, ...) _LWRCL_LOG_COND(::lwrcl::ERROR, logger, _LWRCL_COND_SKIPFIRST_BEFORE, _LWRCL_COND_END, __VA_ARGS__)
#define RCLCPP_ERROR_THROTTLE(logger, clock, duration, ...) _LWRCL_LOG_COND(::lwrcl::ERROR, logger, _LWRCL_COND_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END, __VA_ARGS__)
#define RCLCPP_ERROR_SKIPFIRST_THROTTLE(logger, clock, duration, ...) _LWRCL_LOG_COND(::lwrcl::ERROR, logger, _LWRCL_COND_SKIPFIRST_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END2, __VA_ARGS__)
#define RCLCPP_ERROR_STREAM(logger, stream_arg) _LWRCL_STREAM_COND(::lwrcl::ERROR, logger, _LWRCL_NO_COND, _LWRCL_NO_COND, stream_arg)
#define RCLCPP_ERROR_STREAM_ONCE(logger, stream_arg) _LWRCL_STREAM_COND(::lwrcl::ERROR, logger, _LWRCL_COND_ONCE_BEFORE, _LWRCL_COND_END, stream_arg)
#define RCLCPP_ERROR_STREAM_EXPRESSION(logger, expression, stream_arg) _LWRCL_STREAM_COND(::lwrcl::ERROR, logger, _LWRCL_COND_EXPRESSION_BEFORE(expression), _LWRCL_COND_END1, stream_arg)
#define RCLCPP_ERROR_STREAM_FUNCTION(logger, function, stream_arg) _LWRCL_STREAM_COND(::lwrcl::ERROR, logger, _LWRCL_COND_FUNCTION_BEFORE(function), _LWRCL_COND_END1, stream_arg)
#define RCLCPP_ERROR_STREAM_SKIPFIRST(logger, stream_arg) _LWRCL_STREAM_COND(::lwrcl::ERROR, logger, _LWRCL_COND_SKIPFIRST_BEFORE, _LWRCL_COND_END, stream_arg)
#define RCLCPP_ERROR_STREAM_THROTTLE(logger, clock, duration, stream_arg) _LWRCL_STREAM_COND(::lwrcl::ERROR, logger, _LWRCL_COND_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END, stream_arg)
#define RCLCPP_ERROR_STREAM_SKIPFIRST_THROTTLE(logger, clock, duration, stream_arg) _LWRCL_STREAM_COND(::lwrcl::ERROR, logger, _LWRCL_COND_SKIPFIRST_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END2, stream_arg)

// RCLCPP_FATAL*
#define RCLCPP_FATAL(logger, ...) _LWRCL_LOG_COND(::lwrcl::FATAL, logger, _LWRCL_NO_COND, _LWRCL_NO_COND, __VA_ARGS__)
#define RCLCPP_FATAL_ONCE(logger, ...) _LWRCL_LOG_COND(::lwrcl::FATAL, logger, _LWRCL_COND_ONCE_BEFORE, _LWRCL_COND_END, __VA_ARGS__)
#define RCLCPP_FATAL_EXPRESSION(logger, expression, ...) _LWRCL_LOG_COND(::lwrcl::FATAL, logger, _LWRCL_COND_EXPRESSION_BEFORE(expression), _LWRCL_COND_END1, __VA_ARGS__)
#define RCLCPP_FATAL_FUNCTION(logger, function, ...) _LWRCL_LOG_COND(::lwrcl::FATAL, logger, _LWRCL_COND_FUNCTION_BEFORE(function), _LWRCL_COND_END1, __VA_ARGS__)
#define RCLCPP_FATAL_SKIPFIRST(logger, ...) _LWRCL_LOG_COND(::lwrcl::FATAL, logger, _LWRCL_COND_SKIPFIRST_BEFORE, _LWRCL_COND_END, __VA_ARGS__)
#define RCLCPP_FATAL_THROTTLE(logger, clock, duration, ...) _LWRCL_LOG_COND(::lwrcl::FATAL, logger, _LWRCL_COND_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END, __VA_ARGS__)
#define RCLCPP_FATAL_SKIPFIRST_THROTTLE(logger, clock, duration, ...) _LWRCL_LOG_COND(::lwrcl::FATAL, logger, _LWRCL_COND_SKIPFIRST_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END2, __VA_ARGS__)
#define RCLCPP_FATAL_STREAM(logger, stream_arg) _LWRCL_STREAM_COND(::lwrcl::FATAL, logger, _LWRCL_NO_COND, _LWRCL_NO_COND, stream_arg)
#define RCLCPP_FATAL_STREAM_ONCE(logger, stream_arg) _LWRCL_STREAM_COND(::lwrcl::FATAL, logger, _LWRCL_COND_ONCE_BEFORE, _LWRCL_COND_END, stream_arg)
#define RCLCPP_FATAL_STREAM_EXPRESSION(logger, expression, stream_arg) _LWRCL_STREAM_COND(::lwrcl::FATAL, logger, _LWRCL_COND_EXPRESSION_BEFORE(expression), _LWRCL_COND_END1, stream_arg)
#define RCLCPP_FATAL_STREAM_FUNCTION(logger, function, stream_arg) _LWRCL_STREAM_COND(::lwrcl::FATAL, logger, _LWRCL_COND_FUNCTION_BEFORE(function), _LWRCL_COND_END1, stream_arg)
#define RCLCPP_FATAL_STREAM_SKIPFIRST(logger, stream_arg) _LWRCL_STREAM_COND(::lwrcl::FATAL, logger, _LWRCL_COND_SKIPFIRST_BEFORE, _LWRCL_COND_END, stream_arg)
#define RCLCPP_FATAL_STREAM_THROTTLE(logger, clock, duration, stream_arg) _LWRCL_STREAM_COND(::lwrcl::FATAL, logger, _LWRCL_COND_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END, stream_arg)
#define RCLCPP_FATAL_STREAM_SKIPFIRST_THROTTLE(logger, clock, duration, stream_arg) _LWRCL_STREAM_COND(::lwrcl::FATAL, logger, _LWRCL_COND_SKIPFIRST_THROTTLE_BEFORE(clock, duration), _LWRCL_COND_END2, stream_arg)
