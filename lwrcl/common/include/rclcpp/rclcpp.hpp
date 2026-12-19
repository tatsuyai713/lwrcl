#ifndef RCLCPP_HPP_
#define RCLCPP_HPP_

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>

#include "lwrcl.hpp"
#include "core/names.hpp"
#include "core/callback_group.hpp"
#ifdef LWRCL_HAS_EXECUTOR_BASE
#include "core/wait_set.hpp"
#endif
#include "rmw/rmw.h"
#ifndef LWRCL_ZENOH_PICO
#include "rclcpp/context.hpp"  // Context, InitOptions, ok/shutdown/on_shutdown, signal handlers
#endif
// rclcpp.hpp makes the builtin message types available, as in ROS 2.
#if __has_include("builtin_interfaces/msg/time.hpp")
#include "builtin_interfaces/msg/time.hpp"
#endif
#if __has_include("builtin_interfaces/msg/duration.hpp")
#include "builtin_interfaces/msg/duration.hpp"
#endif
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
#if !defined(LWRCL_ZENOH_PICO) && LWRCL_HAS_MULTI_EXECUTOR
    using MultiThreadedExecutor = lwrcl::executors::MultiThreadedExecutor;
#endif
#ifdef LWRCL_HAS_EXECUTOR_BASE
    using StaticSingleThreadedExecutor = lwrcl::executors::StaticSingleThreadedExecutor;
#endif
  } // namespace executors
#ifdef LWRCL_HAS_EXECUTOR_BASE  // Zenoh and Native: rclcpp::Executor and its API (core/executors.inc)
  using Executor = lwrcl::Executor;
  namespace experimental
  {
    namespace executors
    {
      using EventsExecutor = lwrcl::experimental::executors::EventsExecutor;
      using EventsQueue = lwrcl::experimental::executors::EventsQueue;
      using SimpleEventsQueue = lwrcl::experimental::executors::SimpleEventsQueue;
    } // namespace executors
  } // namespace experimental
#endif
  using Duration = lwrcl::Duration;
  using Time = lwrcl::Time;
  using Rate = lwrcl::Rate;
  using WallRate = lwrcl::WallRate;
  template <class ChronoClock = std::chrono::high_resolution_clock>
  using GenericRate = lwrcl::GenericRate<ChronoClock>;
#ifndef LWRCL_ZENOH_PICO
  using Parameter = lwrcl::Parameter;
#endif
  using Logger = lwrcl::Logger;
  using ClockType = lwrcl::ClockType;
  using CallbackGroup = lwrcl::CallbackGroup;
  using CallbackGroupType = lwrcl::CallbackGroupType;
  using IntraProcessSetting = lwrcl::IntraProcessSetting;
  using PublisherOptions = lwrcl::PublisherOptions;
  using SubscriptionOptions = lwrcl::SubscriptionOptions;
  using PublisherOptionsBase = lwrcl::PublisherOptionsBase;
  using SubscriptionOptionsBase = lwrcl::SubscriptionOptionsBase;
  using PublisherEventCallbacks = lwrcl::PublisherEventCallbacks;
  using SubscriptionEventCallbacks = lwrcl::SubscriptionEventCallbacks;
  using QOSDeadlineRequestedInfo = lwrcl::QOSDeadlineRequestedInfo;
  using QOSDeadlineOfferedInfo = lwrcl::QOSDeadlineOfferedInfo;
  using QOSLivelinessChangedInfo = lwrcl::QOSLivelinessChangedInfo;
  using QOSLivelinessLostInfo = lwrcl::QOSLivelinessLostInfo;
  using QOSMessageLostInfo = lwrcl::QOSMessageLostInfo;
  using QOSOfferedIncompatibleQoSInfo = lwrcl::QOSOfferedIncompatibleQoSInfo;
  using QOSRequestedIncompatibleQoSInfo = lwrcl::QOSRequestedIncompatibleQoSInfo;
  using IncompatibleTypeInfo = lwrcl::IncompatibleTypeInfo;
  using MatchedInfo = lwrcl::MatchedInfo;
  using QOSDeadlineRequestedCallbackType = lwrcl::QOSDeadlineRequestedCallbackType;
  using QOSDeadlineOfferedCallbackType = lwrcl::QOSDeadlineOfferedCallbackType;
  using QOSLivelinessChangedCallbackType = lwrcl::QOSLivelinessChangedCallbackType;
  using QOSLivelinessLostCallbackType = lwrcl::QOSLivelinessLostCallbackType;
  using QOSMessageLostCallbackType = lwrcl::QOSMessageLostCallbackType;
  using QOSOfferedIncompatibleQoSCallbackType = lwrcl::QOSOfferedIncompatibleQoSCallbackType;
  using QOSRequestedIncompatibleQoSCallbackType = lwrcl::QOSRequestedIncompatibleQoSCallbackType;
  using IncompatibleTypeCallbackType = lwrcl::IncompatibleTypeCallbackType;
  using PublisherMatchedCallbackType = lwrcl::PublisherMatchedCallbackType;
  using SubscriptionMatchedCallbackType = lwrcl::SubscriptionMatchedCallbackType;
  using QosPolicyKind = lwrcl::QosPolicyKind;
  using QosOverridingOptions = lwrcl::QosOverridingOptions;
  using TopicStatisticsState = lwrcl::TopicStatisticsState;
  using IntraProcessBufferType = lwrcl::IntraProcessBufferType;
  template <typename Allocator = std::allocator<void>>
  using PublisherOptionsWithAllocator = lwrcl::PublisherOptionsWithAllocator<Allocator>;
  template <typename Allocator = std::allocator<void>>
  using SubscriptionOptionsWithAllocator = lwrcl::SubscriptionOptionsWithAllocator<Allocator>;
#ifndef LWRCL_ZENOH_PICO
  using ParameterType = lwrcl::ParameterType;
  using lwrcl::PARAMETER_NOT_SET;
  using lwrcl::PARAMETER_BOOL;
  using lwrcl::PARAMETER_INTEGER;
  using lwrcl::PARAMETER_DOUBLE;
  using lwrcl::PARAMETER_STRING;
  using lwrcl::PARAMETER_BYTE_ARRAY;
  using lwrcl::PARAMETER_BOOL_ARRAY;
  using lwrcl::PARAMETER_INTEGER_ARRAY;
  using lwrcl::PARAMETER_DOUBLE_ARRAY;
  using lwrcl::PARAMETER_STRING_ARRAY;
  using ParameterTypeException = lwrcl::ParameterTypeException;
  using ParameterValue = lwrcl::ParameterValue;
  using lwrcl::to_string; // to_string(ParameterType), to_string(const ParameterValue &)
  namespace exceptions = lwrcl::exceptions;
#ifdef LWRCL_CORE_PARAMETER_TYPES_HPP_  // backends with the common parameter API (Zenoh, Native)
  namespace node_interfaces = lwrcl::node_interfaces;
#endif
#endif
#ifndef LWRCL_ZENOH_PICO
  using SerializedMessage = lwrcl::SerializedMessage;
  template <typename T>
  using Serialization = ::lwrcl::Serialization<T>;
#if defined(LWRCL_HAS_GENERIC_TOPICS) || defined(LWRCL_NATIVE_IPC)
  using GenericPublisher = ::lwrcl::GenericPublisher;
  using GenericSubscription = ::lwrcl::GenericSubscription;
#endif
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

#ifndef LWRCL_ZENOH_PICO
  // Common bases of the entity classes, e.g. to keep different subscriptions in one container.
#ifdef LWRCL_NATIVE_IPC
  using SubscriptionBase = lwrcl::inprocess::Pending;
  using ServiceBase = lwrcl::native::ServiceBase;
  using ClientBase = lwrcl::native::ClientBase;
#else
  using SubscriptionBase = lwrcl::ISubscription;
  using ServiceBase = lwrcl::IService;
  using ClientBase = lwrcl::IClient;
#endif
  using PublisherBase = lwrcl::IPublisher;
  using ExecutorOptions = lwrcl::ExecutorOptions;
#endif

  using TimerBase = lwrcl::TimerBase;
  template <typename CallbackT = std::function<void()>>
  using WallTimer = lwrcl::WallTimer<CallbackT>;

#ifndef LWRCL_ZENOH_PICO
#ifdef LWRCL_HAS_EXECUTOR_BASE  // Zenoh and Native: rclcpp's wait set API (core/wait_set.hpp)
  template <bool ThreadSafe>
  using WaitSetTemplate = lwrcl::WaitSetTemplate<ThreadSafe>;
  using WaitSet = lwrcl::DynamicWaitSet;
  using ThreadSafeWaitSet = lwrcl::ThreadSafeWaitSet;
  template <size_t NumberOfSubscriptions, size_t NumberOfGuardCondtions, size_t NumberOfTimers,
            size_t NumberOfClients, size_t NumberOfServices, size_t NumberOfWaitables>
  using StaticWaitSet = lwrcl::StaticWaitSet<NumberOfSubscriptions, NumberOfGuardCondtions, NumberOfTimers,
                                             NumberOfClients, NumberOfServices, NumberOfWaitables>;
  template <class WaitSetT>
  using WaitResult = lwrcl::WaitResultTemplate<WaitSetT>;
  using GuardCondition = lwrcl::GuardCondition;
  using Waitable = lwrcl::Waitable;
  using SubscriptionWaitSetMask = lwrcl::SubscriptionWaitSetMask;
#else
  using WaitSet = lwrcl::WaitSet;
  using WaitResult = lwrcl::WaitResult;
#endif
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

#ifdef LWRCL_ZENOH_PICO  // the other backends: rclcpp/context.hpp
  inline bool ok()
  {
    return lwrcl::ok();
  }
#endif
  inline void spin(std::shared_ptr<Node> node)
  {
    lwrcl::spin(node);
  }
  inline void spin_some(std::shared_ptr<Node> node)
  {
    lwrcl::spin_some(node);
  }
  // As rclcpp, shutdown() and sleep_for() report success.
#ifdef LWRCL_ZENOH_PICO  // the other backends: rclcpp/context.hpp
  inline bool shutdown()
  {
    lwrcl::shutdown();
    return true;
  }
#endif
  inline bool sleep_for(const Duration &duration)
  {
    lwrcl::sleep_for(duration);
    return lwrcl::ok();
  }
  template <typename Rep, typename Period>
  inline bool sleep_for(const std::chrono::duration<Rep, Period> &duration)
  {
    lwrcl::sleep_for(Duration(duration));
    return lwrcl::ok();
  }
  // The arguments that are not ROS arguments (everything outside --ros-args ... [--]).
  inline std::vector<std::string> remove_ros_arguments(int argc, char const *const *argv)
  {
    std::vector<std::string> out;
    bool in_ros_args = false;
    for (int i = 0; i < argc; ++i)
    {
      if (argv == nullptr || argv[i] == nullptr) continue;
      const std::string arg(argv[i]);
      if (arg == "--ros-args")
      {
        in_ros_args = true;
        continue;
      }
      if (in_ros_args && arg == "--")
      {
        in_ros_args = false;
        continue;
      }
      if (!in_ros_args) out.push_back(arg);
    }
    return out;
  }
#ifdef LWRCL_ZENOH_PICO
  inline void init(int argc, char *argv[])
  {
    lwrcl::init(argc, argv);
    lwrcl::core::set_global_arguments(argc, argv);
  }
  inline void init(int argc, const char *const *argv)
  {
    lwrcl::init(argc, const_cast<char **>(argv));
    lwrcl::core::set_global_arguments(argc, argv);
  }
  inline void init(int argc, std::nullptr_t)
  {
    lwrcl::init(argc, static_cast<char **>(nullptr));
  }
#else
  // As rclcpp::init(argc, argv): the default InitOptions and SIGINT/SIGTERM handlers.
  inline void init(int argc, char *argv[])
  {
    init(argc, argv, InitOptions());
  }
  inline void init(int argc, const char *const *argv)
  {
    init(argc, argv, InitOptions());
  }
  inline void init(int argc, std::nullptr_t)
  {
    init(argc, static_cast<const char *const *>(nullptr), InitOptions());
  }
#endif
#ifndef LWRCL_ZENOH_PICO
  template <typename DurationT = std::chrono::nanoseconds>
  inline FutureReturnCode spin_until_future_complete(
      std::shared_ptr<Node> node,
      std::shared_ptr<FutureBase> future,
      const DurationT &timeout = std::chrono::nanoseconds(-1))
  {
    return lwrcl::spin_until_future_complete(node, future, timeout);
  }
  template <typename FutureT, typename DurationT = std::chrono::nanoseconds,
            typename = decltype(std::declval<const FutureT &>().wait_for(std::chrono::seconds(0)))>
  inline FutureReturnCode spin_until_future_complete(
      std::shared_ptr<Node> node,
      const FutureT &future,
      const DurationT &timeout = std::chrono::nanoseconds(-1))
  {
    return lwrcl::spin_until_future_complete(node, future, timeout);
  }
#ifdef LWRCL_HAS_EXECUTOR_BASE
  // rclcpp::spin_until_future_complete(node, ...) for nodes derived from rclcpp::Node.
  template <typename NodeT, typename FutureT, typename DurationT = std::chrono::nanoseconds,
            typename = std::enable_if_t<std::is_base_of<Node, NodeT>::value && !std::is_same<Node, NodeT>::value>>
  inline FutureReturnCode spin_until_future_complete(
      std::shared_ptr<NodeT> node, const FutureT &future, const DurationT &timeout = std::chrono::nanoseconds(-1))
  {
    return spin_until_future_complete(std::static_pointer_cast<Node>(node), future, timeout);
  }
  namespace executors
  {
    // rclcpp::executors::spin_node_until_future_complete / spin_node_once / spin_node_some.
    template <typename FutureT, typename DurationT = std::chrono::nanoseconds>
    inline FutureReturnCode spin_node_until_future_complete(
        lwrcl::Executor &executor, std::shared_ptr<Node> node, const FutureT &future,
        const DurationT &timeout = std::chrono::nanoseconds(-1))
    {
      executor.add_node(node);
      const auto result = executor.spin_until_future_complete(
          future, std::chrono::duration_cast<std::chrono::nanoseconds>(timeout));
      executor.remove_node(node);
      return result;
    }
  } // namespace executors
#endif
#endif

  namespace detail
  {
    // A clock that went backwards (simulation reset, system time step) logs at once and restarts
    // the period from the new time, instead of staying silent until it catches up.
    inline bool should_log_throttled(std::atomic<int64_t> &last_ns, int64_t now_ns, int64_t period_ms)
    {
      const int64_t period_ns = period_ms <= 0 ? 0 : period_ms * 1000000LL;
      int64_t prev = last_ns.load(std::memory_order_relaxed);
      while (true)
      {
        if (prev != std::numeric_limits<int64_t>::min() && now_ns >= prev && (now_ns - prev) < period_ns)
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
// Node interfaces, create_timer/create_publisher/... free functions, TimeSource, graph types.
#ifdef LWRCL_CORE_NODE_INTERFACES_HPP_
#include "core/rclcpp_node_api.hpp"
#endif

// ---------------------------------------------------------------------------------------------
// Logging macros: every variant of rclcpp/logging.hpp. As rclcpp, the first argument must be an
// rclcpp::Logger, messages below the logger's level are skipped without evaluating the arguments
// (INFO by default; set_level(), --ros-args --log-level [name:=]level or LWRCL_LOG_LEVEL),
// THROTTLE durations are milliseconds, and printf-style arguments are checked: passing a
// std::string where "%s" expects a C string is a compile error.
// ---------------------------------------------------------------------------------------------
#define RCLCPP_SMART_PTR_ALIASES_ONLY(...)                     \
  using SharedPtr = std::shared_ptr<__VA_ARGS__>;              \
  using ConstSharedPtr = std::shared_ptr<const __VA_ARGS__>;   \
  using WeakPtr = std::weak_ptr<__VA_ARGS__>;                  \
  using ConstWeakPtr = std::weak_ptr<const __VA_ARGS__>;       \
  using UniquePtr = std::unique_ptr<__VA_ARGS__>;
#define RCLCPP_SMART_PTR_DEFINITIONS(...)                      \
  RCLCPP_SMART_PTR_ALIASES_ONLY(__VA_ARGS__)                   \
  template <typename... Args>                                  \
  static std::shared_ptr<__VA_ARGS__> make_shared(Args &&...args) \
  {                                                            \
    return std::make_shared<__VA_ARGS__>(std::forward<Args>(args)...); \
  }                                                            \
  template <typename... Args>                                  \
  static std::unique_ptr<__VA_ARGS__> make_unique(Args &&...args) \
  {                                                            \
    return std::unique_ptr<__VA_ARGS__>(new __VA_ARGS__(std::forward<Args>(args)...)); \
  }
#define RCLCPP_SMART_PTR_DEFINITIONS_NOT_COPYABLE(...) RCLCPP_SMART_PTR_DEFINITIONS(__VA_ARGS__)
#define RCLCPP_DISABLE_COPY(...)                               \
  __VA_ARGS__(const __VA_ARGS__ &) = delete;                   \
  __VA_ARGS__ &operator=(const __VA_ARGS__ &) = delete;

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


#if LWRCL_HAS_PARAMETER_SERVICES
// As rclcpp.hpp: the parameter clients and the parameter event handler (Zenoh and Native).
#include "rclcpp/parameter_client.hpp"
#include "rclcpp/parameter_event_handler.hpp"
#endif

#endif // RCLCPP_HPP_
