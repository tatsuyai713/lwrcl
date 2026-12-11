#ifndef RCUTILS__LOGGING_MACROS_H_
#define RCUTILS__LOGGING_MACROS_H_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <limits>

#define RCUTILS_STEADY_TIME 0

#define RCUTILS_LOG_ERROR(...) \
  do { \
    std::fprintf(stderr, __VA_ARGS__); \
    std::fprintf(stderr, "\n"); \
  } while (0)

#define RCUTILS_LOG_WARN(...) \
  do { \
    std::fprintf(stderr, __VA_ARGS__); \
    std::fprintf(stderr, "\n"); \
  } while (0)

#define RCUTILS_LOG_WARN_THROTTLE(clock, duration_ms, ...) \
  do { \
    (void)(clock); \
    static std::atomic<int64_t> _rcutils_last_ns{std::numeric_limits<int64_t>::min()}; \
    const int64_t _rcutils_now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>( \
      std::chrono::steady_clock::now().time_since_epoch()).count(); \
    const int64_t _rcutils_period_ns = static_cast<int64_t>(duration_ms) <= 0 \
      ? 0 : static_cast<int64_t>(duration_ms) * 1000000LL; \
    int64_t _rcutils_prev = _rcutils_last_ns.load(std::memory_order_relaxed); \
    bool _rcutils_should_log = false; \
    while (true) { \
      if (_rcutils_prev != std::numeric_limits<int64_t>::min() && \
          (_rcutils_now_ns - _rcutils_prev) < _rcutils_period_ns) { \
        break; \
      } \
      if (_rcutils_last_ns.compare_exchange_weak( \
            _rcutils_prev, _rcutils_now_ns, std::memory_order_relaxed)) { \
        _rcutils_should_log = true; \
        break; \
      } \
    } \
    if (_rcutils_should_log) { \
      std::fprintf(stderr, __VA_ARGS__); \
      std::fprintf(stderr, "\n"); \
    } \
  } while (0)

#endif  // RCUTILS__LOGGING_MACROS_H_
