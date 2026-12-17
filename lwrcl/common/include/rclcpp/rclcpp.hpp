#ifndef RCLCPP_HPP_
#define RCLCPP_HPP_

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <sstream>
#include <string>

#include "lwrcl.hpp"
#if defined(LWRCL_NATIVE_IPC) && !defined(LWRCL_NATIVE_RUNTIME)
#error "Native requires the standalone native runtime and IDL. Do not mix middleware headers."
#endif

namespace rclcpp
{
#ifndef LWRCL_ZENOH_PICO
#ifndef LWRCL_NATIVE_IPC
  using DomainParticipant = lwrcl::DomainParticipant;
#endif
#endif
  using Clock = lwrcl::Clock;
  using Node = lwrcl::Node;
#ifndef LWRCL_ZENOH_PICO
  using NodeOptions = lwrcl::Node::NodeOptions;
#endif
  namespace executors
  {
    using SingleThreadedExecutor = lwrcl::executors::SingleThreadedExecutor;
#ifndef LWRCL_ZENOH_PICO
    using MultiThreadedExecutor = lwrcl::executors::MultiThreadedExecutor;
#endif
  } // namespace executors
  using Duration = lwrcl::Duration;
  using Time = lwrcl::Time;
  using Rate = lwrcl::Rate;
  using WallRate = lwrcl::WallRate;
#ifndef LWRCL_ZENOH_PICO
  using Parameter = lwrcl::Parameter;
#endif
  using Logger = lwrcl::Logger;
#ifndef LWRCL_ZENOH_PICO
  using SerializedMessage = lwrcl::SerializedMessage;
  template <typename T>
  using Serialization = ::lwrcl::Serialization<T>;
  template <typename T>
  using Service = ::lwrcl::Service<T>;
  template <typename T>
  using Client = ::lwrcl::Client<T>;
  using FutureBase = lwrcl::FutureBase;
  template <typename T>
  using TypedFuture = ::lwrcl::TypedFuture<T>;
  using FutureReturnCode = lwrcl::FutureReturnCode;
#endif
  template <typename MessageType>
  using Subscription = ::lwrcl::Subscription<MessageType>;
  template <typename MessageType>
  using Publisher = ::lwrcl::Publisher<MessageType>;
#ifndef LWRCL_ZENOH_PICO
  template <typename MessageType>
  using LoanedMessage = ::lwrcl::LoanedMessage<MessageType>;
  template <typename MessageType>
  using LoanedSubscriptionMessage = ::lwrcl::LoanedSubscriptionMessage<MessageType>;
#endif

  using TimerBase = lwrcl::TimerBase;
  template <typename CallbackT = std::function<void()>>
  using WallTimer = lwrcl::WallTimer<CallbackT>;

#ifndef LWRCL_ZENOH_PICO
  using WaitSet = lwrcl::WaitSet;
  using WaitResult = lwrcl::WaitResult;
  using WaitResultKind = lwrcl::WaitResultKind;
  using MessageInfo = lwrcl::MessageInfo;
#endif

  // QoS Profiles & Policies
  using QoS = lwrcl::QoS;
  using HistoryPolicy = lwrcl::QoS::HistoryPolicy;
  using ReliabilityPolicy = lwrcl::QoS::ReliabilityPolicy;
  using DurabilityPolicy = lwrcl::QoS::DurabilityPolicy;
  using LivelinessPolicy = lwrcl::QoS::LivelinessPolicy;
  using SensorDataQoS = lwrcl::SensorDataQoS;
  using ClockQoS = lwrcl::ClockQoS;
  using SystemDefaultsQoS = lwrcl::SystemDefaultsQoS;
  using ServicesQoS = lwrcl::ServicesQoS;
  using ParametersQoS = lwrcl::ParametersQoS;
  using ParameterEventsQoS = lwrcl::ParameterEventsQoS;
  using BestEffortQoS = lwrcl::BestEffortQoS;
  using ReliableQoS = lwrcl::ReliableQoS;
  using QoSInitialization = lwrcl::QoSInitialization;

  inline Logger get_logger(const std::string &name)
  {
    return Logger(name);
  }

  inline bool ok()
  {
    return lwrcl::ok();
  }
  inline void spin(std::shared_ptr<Node> node)
  {
    lwrcl::spin(node);
  }
  inline void spin_some(std::shared_ptr<Node> node)
  {
    lwrcl::spin_some(node);
  }
  inline void shutdown()
  {
    lwrcl::shutdown();
  }
  inline void sleep_for(const Duration &duration)
  {
    lwrcl::sleep_for(duration);
  }
  template <typename Rep, typename Period>
  inline void sleep_for(const std::chrono::duration<Rep, Period> &duration)
  {
    lwrcl::sleep_for(Duration(duration));
  }
  inline void init(int argc, char *argv[])
  {
    lwrcl::init(argc, argv);
  }
  inline void init(int argc, const char *const *argv)
  {
    lwrcl::init(argc, const_cast<char **>(argv));
  }
  inline void init(int argc, std::nullptr_t)
  {
    lwrcl::init(argc, static_cast<char **>(nullptr));
  }
#ifndef LWRCL_ZENOH_PICO
  template <typename DurationT = std::chrono::nanoseconds>
  inline FutureReturnCode spin_until_future_complete(
      std::shared_ptr<Node> node,
      std::shared_ptr<FutureBase> future,
      const DurationT &timeout = std::chrono::nanoseconds(-1))
  {
    return lwrcl::spin_until_future_complete(node, future, timeout);
  }
  template <typename ResponseT, typename DurationT = std::chrono::nanoseconds>
  inline FutureReturnCode spin_until_future_complete(
      std::shared_ptr<Node> node,
      const std::shared_future<ResponseT> &future,
      const DurationT &timeout = std::chrono::nanoseconds(-1))
  {
    return lwrcl::spin_until_future_complete(node, future, timeout);
  }
#endif

  namespace detail
  {
    inline bool should_log_throttled(std::atomic<int64_t> &last_ns, int64_t now_ns, int64_t period_ms)
    {
      const int64_t period_ns = period_ms <= 0 ? 0 : period_ms * 1000000LL;
      int64_t prev = last_ns.load(std::memory_order_relaxed);
      while (true)
      {
        if (prev != std::numeric_limits<int64_t>::min() && (now_ns - prev) < period_ns)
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

    inline int64_t clock_now_ns(const std::shared_ptr<Clock> &clock)
    {
      return clock ? clock->now().nanoseconds() : Clock(Clock::ClockType::STEADY_TIME).now().nanoseconds();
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

// Include QoS helper functions from qos.hpp
#include "rclcpp/qos.hpp"

// Basic logger macros
#define RCLCPP_DEBUG(logger, ...) (logger).log(lwrcl::DEBUG, __VA_ARGS__)
#define RCLCPP_INFO(logger, ...) (logger).log(lwrcl::INFO, __VA_ARGS__)
#define RCLCPP_WARN(logger, ...) (logger).log(lwrcl::WARN, __VA_ARGS__)
#define RCLCPP_ERROR(logger, ...) (logger).log(lwrcl::ERROR, __VA_ARGS__)
#define RCLCPP_FATAL(logger, ...) (logger).log(lwrcl::ERROR, __VA_ARGS__)

// Stream logger macros (accepts std::ostream-style expressions)
#define RCLCPP_DEBUG_STREAM(logger, stream_arg) do { \
    std::ostringstream _lwrcl_ss_; _lwrcl_ss_ << stream_arg; \
    (logger).log(lwrcl::DEBUG, "%s", _lwrcl_ss_.str().c_str()); } while (0)
#define RCLCPP_INFO_STREAM(logger, stream_arg) do { \
    std::ostringstream _lwrcl_ss_; _lwrcl_ss_ << stream_arg; \
    (logger).log(lwrcl::INFO, "%s", _lwrcl_ss_.str().c_str()); } while (0)
#define RCLCPP_WARN_STREAM(logger, stream_arg) do { \
    std::ostringstream _lwrcl_ss_; _lwrcl_ss_ << stream_arg; \
    (logger).log(lwrcl::WARN, "%s", _lwrcl_ss_.str().c_str()); } while (0)
#define RCLCPP_ERROR_STREAM(logger, stream_arg) do { \
    std::ostringstream _lwrcl_ss_; _lwrcl_ss_ << stream_arg; \
    (logger).log(lwrcl::ERROR, "%s", _lwrcl_ss_.str().c_str()); } while (0)
#define RCLCPP_FATAL_STREAM(logger, stream_arg) do { \
    std::ostringstream _lwrcl_ss_; _lwrcl_ss_ << stream_arg; \
    (logger).log(lwrcl::ERROR, "%s", _lwrcl_ss_.str().c_str()); } while (0)

// Thread-safe, overflow-free throttled logger macros
#define _LWRCL_LOG_THROTTLE_IMPL(level, logger, clock, duration_ms, ...) do { \
    static std::atomic<int64_t> _lwrcl_last_ns_{std::numeric_limits<int64_t>::min()}; \
    const int64_t _lwrcl_now_ns_ = ::rclcpp::detail::clock_now_ns(clock); \
    if (::rclcpp::detail::should_log_throttled( \
            _lwrcl_last_ns_, _lwrcl_now_ns_, static_cast<int64_t>(duration_ms))) { \
      (logger).log((level), __VA_ARGS__); \
    } \
  } while (0)

#define RCLCPP_DEBUG_THROTTLE(logger, clock, duration_ms, ...) \
  _LWRCL_LOG_THROTTLE_IMPL(lwrcl::DEBUG, logger, clock, duration_ms, __VA_ARGS__)
#define RCLCPP_INFO_THROTTLE(logger, clock, duration_ms, ...) \
  _LWRCL_LOG_THROTTLE_IMPL(lwrcl::INFO, logger, clock, duration_ms, __VA_ARGS__)
#define RCLCPP_WARN_THROTTLE(logger, clock, duration_ms, ...) \
  _LWRCL_LOG_THROTTLE_IMPL(lwrcl::WARN, logger, clock, duration_ms, __VA_ARGS__)
#define RCLCPP_ERROR_THROTTLE(logger, clock, duration_ms, ...) \
  _LWRCL_LOG_THROTTLE_IMPL(lwrcl::ERROR, logger, clock, duration_ms, __VA_ARGS__)
#define RCLCPP_FATAL_THROTTLE(logger, clock, duration_ms, ...) \
  _LWRCL_LOG_THROTTLE_IMPL(lwrcl::ERROR, logger, clock, duration_ms, __VA_ARGS__)

// Stream + throttle macros
#define _LWRCL_LOG_STREAM_THROTTLE_IMPL(level, logger, clock, duration_ms, stream_arg) do { \
    static std::atomic<int64_t> _lwrcl_last_ns_{std::numeric_limits<int64_t>::min()}; \
    const int64_t _lwrcl_now_ns_ = ::rclcpp::detail::clock_now_ns(clock); \
    if (::rclcpp::detail::should_log_throttled( \
            _lwrcl_last_ns_, _lwrcl_now_ns_, static_cast<int64_t>(duration_ms))) { \
      std::ostringstream _lwrcl_ss_; _lwrcl_ss_ << stream_arg; \
      (logger).log((level), "%s", _lwrcl_ss_.str().c_str()); \
    } \
  } while (0)

#define RCLCPP_DEBUG_STREAM_THROTTLE(logger, clock, duration_ms, stream_arg) \
  _LWRCL_LOG_STREAM_THROTTLE_IMPL(lwrcl::DEBUG, logger, clock, duration_ms, stream_arg)
#define RCLCPP_INFO_STREAM_THROTTLE(logger, clock, duration_ms, stream_arg) \
  _LWRCL_LOG_STREAM_THROTTLE_IMPL(lwrcl::INFO, logger, clock, duration_ms, stream_arg)
#define RCLCPP_WARN_STREAM_THROTTLE(logger, clock, duration_ms, stream_arg) \
  _LWRCL_LOG_STREAM_THROTTLE_IMPL(lwrcl::WARN, logger, clock, duration_ms, stream_arg)
#define RCLCPP_ERROR_STREAM_THROTTLE(logger, clock, duration_ms, stream_arg) \
  _LWRCL_LOG_STREAM_THROTTLE_IMPL(lwrcl::ERROR, logger, clock, duration_ms, stream_arg)
#define RCLCPP_FATAL_STREAM_THROTTLE(logger, clock, duration_ms, stream_arg) \
  _LWRCL_LOG_STREAM_THROTTLE_IMPL(lwrcl::ERROR, logger, clock, duration_ms, stream_arg)

// Thread-safe once logger macros
#define _LWRCL_LOG_ONCE_IMPL(level, logger, ...) do { \
    static std::atomic<bool> _lwrcl_once_{false}; \
    if (!_lwrcl_once_.exchange(true, std::memory_order_relaxed)) { \
      (logger).log((level), __VA_ARGS__); \
    } \
  } while (0)

#define RCLCPP_DEBUG_ONCE(logger, ...) _LWRCL_LOG_ONCE_IMPL(lwrcl::DEBUG, logger, __VA_ARGS__)
#define RCLCPP_INFO_ONCE(logger, ...) _LWRCL_LOG_ONCE_IMPL(lwrcl::INFO, logger, __VA_ARGS__)
#define RCLCPP_WARN_ONCE(logger, ...) _LWRCL_LOG_ONCE_IMPL(lwrcl::WARN, logger, __VA_ARGS__)
#define RCLCPP_ERROR_ONCE(logger, ...) _LWRCL_LOG_ONCE_IMPL(lwrcl::ERROR, logger, __VA_ARGS__)
#define RCLCPP_FATAL_ONCE(logger, ...) _LWRCL_LOG_ONCE_IMPL(lwrcl::ERROR, logger, __VA_ARGS__)

// Stream + once macros
#define _LWRCL_LOG_STREAM_ONCE_IMPL(level, logger, stream_arg) do { \
    static std::atomic<bool> _lwrcl_once_{false}; \
    if (!_lwrcl_once_.exchange(true, std::memory_order_relaxed)) { \
      std::ostringstream _lwrcl_ss_; _lwrcl_ss_ << stream_arg; \
      (logger).log((level), "%s", _lwrcl_ss_.str().c_str()); \
    } \
  } while (0)

#define RCLCPP_DEBUG_STREAM_ONCE(logger, stream_arg) _LWRCL_LOG_STREAM_ONCE_IMPL(lwrcl::DEBUG, logger, stream_arg)
#define RCLCPP_INFO_STREAM_ONCE(logger, stream_arg) _LWRCL_LOG_STREAM_ONCE_IMPL(lwrcl::INFO, logger, stream_arg)
#define RCLCPP_WARN_STREAM_ONCE(logger, stream_arg) _LWRCL_LOG_STREAM_ONCE_IMPL(lwrcl::WARN, logger, stream_arg)
#define RCLCPP_ERROR_STREAM_ONCE(logger, stream_arg) _LWRCL_LOG_STREAM_ONCE_IMPL(lwrcl::ERROR, logger, stream_arg)
#define RCLCPP_FATAL_STREAM_ONCE(logger, stream_arg) _LWRCL_LOG_STREAM_ONCE_IMPL(lwrcl::ERROR, logger, stream_arg)

// Skip-first logger macros
#define _LWRCL_LOG_SKIPFIRST_IMPL(level, logger, ...) do { \
    static std::atomic<bool> _lwrcl_seen_{false}; \
    if (_lwrcl_seen_.exchange(true, std::memory_order_relaxed)) { \
      (logger).log((level), __VA_ARGS__); \
    } \
  } while (0)

#define RCLCPP_DEBUG_SKIPFIRST(logger, ...) _LWRCL_LOG_SKIPFIRST_IMPL(lwrcl::DEBUG, logger, __VA_ARGS__)
#define RCLCPP_INFO_SKIPFIRST(logger, ...) _LWRCL_LOG_SKIPFIRST_IMPL(lwrcl::INFO, logger, __VA_ARGS__)
#define RCLCPP_WARN_SKIPFIRST(logger, ...) _LWRCL_LOG_SKIPFIRST_IMPL(lwrcl::WARN, logger, __VA_ARGS__)
#define RCLCPP_ERROR_SKIPFIRST(logger, ...) _LWRCL_LOG_SKIPFIRST_IMPL(lwrcl::ERROR, logger, __VA_ARGS__)
#define RCLCPP_FATAL_SKIPFIRST(logger, ...) _LWRCL_LOG_SKIPFIRST_IMPL(lwrcl::ERROR, logger, __VA_ARGS__)

#endif // RCLCPP_HPP_
