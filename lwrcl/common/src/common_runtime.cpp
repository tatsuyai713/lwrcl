#include "clock_time_duration.hpp"
#include "logger.hpp"
#include "parameter.hpp"
#include "qos.hpp"
#include "rate.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <unistd.h>

#if defined(__ANDROID__)
#include <android/log.h>
#endif

namespace lwrcl
{
  // Provided by each backend's lwrcl.cpp
  extern bool ok(void);

  NodeParameters node_parameters;
  std::mutex node_parameters_mutex;

  const RMWQoSProfile rmw_qos_profile_default = {
      10,
      RMWQoSHistoryPolicy::KEEP_LAST,
      RMWQoSReliabilityPolicy::RELIABLE,
      RMWQoSDurabilityPolicy::VOLATILE};

  const RMWQoSProfile rmw_qos_profile_sensor_data = {
      5,
      RMWQoSHistoryPolicy::KEEP_LAST,
      RMWQoSReliabilityPolicy::BEST_EFFORT,
      RMWQoSDurabilityPolicy::VOLATILE};

  const RMWQoSProfile rmw_qos_profile_parameters = {
      1000,
      RMWQoSHistoryPolicy::KEEP_LAST,
      RMWQoSReliabilityPolicy::RELIABLE,
      RMWQoSDurabilityPolicy::VOLATILE};

  const RMWQoSProfile rmw_qos_profile_services_default = {
      10,
      RMWQoSHistoryPolicy::KEEP_LAST,
      RMWQoSReliabilityPolicy::RELIABLE,
      RMWQoSDurabilityPolicy::VOLATILE};

  const RMWQoSProfile rmw_qos_profile_parameter_events = {
      1000,
      RMWQoSHistoryPolicy::KEEP_LAST,
      RMWQoSReliabilityPolicy::RELIABLE,
      RMWQoSDurabilityPolicy::VOLATILE};

  namespace
  {
    // Never destroyed: nodes that outlive main() may still log from their destructors.
    std::mutex &logger_mutex()
    {
      static std::mutex *const mtx = new std::mutex();
      return *mtx;
    }

    Duration checked_rate_period(const Duration &period)
    {
      if (period.nanoseconds() <= 0) throw std::invalid_argument("period must be greater than zero");
      return period;
    }

    Duration period_from_rate_hz(double rate_hz)
    {
      if (!std::isfinite(rate_hz) || rate_hz <= 0.0)
      {
        throw std::invalid_argument("rate_hz must be finite and greater than zero");
      }
      return Duration(std::chrono::duration<double>(1.0 / rate_hz));
    }

    void format_and_print_log(
        LogLevel level,
        const std::string *node_name,
        const char *format,
        va_list args)
    {
      auto now = std::chrono::system_clock::now();
      auto now_sec = std::chrono::time_point_cast<std::chrono::seconds>(now);
      auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - now_sec);
      auto timestamp = std::chrono::system_clock::to_time_t(now);
      char timestamp_buf[80];
      struct tm local_time_buf{};
      auto *local_time = localtime_r(&timestamp, &local_time_buf);
      if (local_time != nullptr)
      {
        std::strftime(timestamp_buf, sizeof(timestamp_buf), "%Y-%m-%d %H:%M:%S", local_time);
      }
      else
      {
        std::snprintf(timestamp_buf, sizeof(timestamp_buf), "0000-00-00 00:00:00");
        ms = std::chrono::milliseconds(0);
      }

      va_list args_copy;
      va_copy(args_copy, args);
      const int needed = format != nullptr ? std::vsnprintf(nullptr, 0, format, args_copy) : 0;
      va_end(args_copy);

      std::string formatted;
      if (needed > 0)
      {
        formatted.resize(static_cast<size_t>(needed));
        std::vsnprintf(&formatted[0], static_cast<size_t>(needed) + 1, format, args);
      }

      const char *label = "Unknown log level";
      const char *color = "";
      switch (level)
      {
      case DEBUG: label = "DEBUG"; color = "\033[0;36m"; break;
      case INFO: label = "INFO"; color = "\033[0;37m"; break;
      case WARN: label = "WARN"; color = "\033[0;33m"; break;
      case ERROR: label = "ERROR"; color = "\033[0;31m"; break;
      case FATAL: label = "FATAL"; color = "\033[0;35m"; break;
      }

      // Keep stdout as the LWRCL default. Do not put escape codes in pipes or files.
      const auto *use_stdout = std::getenv("RCUTILS_LOGGING_USE_STDOUT");
      auto *stream = use_stdout && std::strcmp(use_stdout, "0") == 0 ? stderr : stdout;
      const auto *setting = std::getenv("RCUTILS_COLORIZED_OUTPUT");
      const bool colored = setting && *setting ? std::strcmp(setting, "1") == 0
                                             : ::isatty(::fileno(stream)) == 1;
      std::ostringstream msg;
      if (colored) msg << color;
      msg << '[' << label << ']';
      if (colored) msg << "\033[0m";
      msg << " [" << timestamp_buf << "." << std::setfill('0') << std::setw(3) << ms.count() << "]";
      if (node_name != nullptr && !node_name->empty())
      {
        msg << " [" << *node_name << "]";
      }
      msg << ": " << formatted;
      if (formatted.empty() || formatted.back() != '\n') msg << '\n';

      const std::string line = msg.str();
      std::lock_guard<std::mutex> lock(logger_mutex());
      std::fwrite(line.data(), 1, line.size(), stream);
      std::fflush(stream);
#if defined(__ANDROID__)
      // stdout is discarded for Android apps: mirror every log line to logcat.
      int priority = ANDROID_LOG_INFO;
      switch (level)
      {
      case DEBUG: priority = ANDROID_LOG_DEBUG; break;
      case WARN: priority = ANDROID_LOG_WARN; break;
      case ERROR: priority = ANDROID_LOG_ERROR; break;
      case FATAL: priority = ANDROID_LOG_FATAL; break;
      default: break;
      }
      const std::string tag = node_name != nullptr && !node_name->empty() ? *node_name : std::string("lwrcl");
      __android_log_write(priority, tag.c_str(), formatted.c_str());
#endif
    }

  } // namespace

  // -------------------------------------------------------------------------
  // Environment helpers
  // -------------------------------------------------------------------------
  int get_default_domain_id()
  {
    const char *env = std::getenv("ROS_DOMAIN_ID");
    if (env == nullptr || env[0] == '\0')
    {
      return 0;
    }
    char *end = nullptr;
    errno = 0;
    long val = std::strtol(env, &end, 10);
    if (end == env || *end != '\0' || errno == ERANGE || val < 0 || val > 232)
    {
      return 0;
    }
    return static_cast<int>(val);
  }

  // -------------------------------------------------------------------------
  // Parameter implementation
  // -------------------------------------------------------------------------
  std::string to_string(ParameterType type)
  {
    switch (type)
    {
    case PARAMETER_NOT_SET: return "not set";
    case PARAMETER_BOOL: return "bool";
    case PARAMETER_INTEGER: return "integer";
    case PARAMETER_DOUBLE: return "double";
    case PARAMETER_STRING: return "string";
    case PARAMETER_BYTE_ARRAY: return "byte_array";
    case PARAMETER_BOOL_ARRAY: return "bool_array";
    case PARAMETER_INTEGER_ARRAY: return "integer_array";
    case PARAMETER_DOUBLE_ARRAY: return "double_array";
    case PARAMETER_STRING_ARRAY: return "string_array";
    }
    return "unknown type";
  }

  Parameter::Parameter() : name_(), value_(std::monostate{}), type_(Type::UNKNOWN) {}

  Parameter::Parameter(const std::string &name) : name_(name), value_(std::monostate{}), type_(PARAMETER_NOT_SET) {}

  Parameter::Parameter(const std::string &name, bool value)
      : name_(name), value_(value), type_(Type::BOOL) {}

  Parameter::Parameter(const std::string &name, int value)
      : name_(name), value_(static_cast<int64_t>(value)), type_(Type::INT) {}

  Parameter::Parameter(const std::string &name, int64_t value)
      : name_(name), value_(value), type_(Type::INT) {}

  Parameter::Parameter(const std::string &name, double value)
      : name_(name), value_(value), type_(Type::DOUBLE) {}

  Parameter::Parameter(const std::string &name, const std::string &value)
      : name_(name), value_(value), type_(Type::STRING) {}

  Parameter::Parameter(const std::string &name, const char *value)
      : name_(name), value_(std::string(value != nullptr ? value : "")), type_(Type::STRING) {}

  Parameter::Parameter(const std::string &name, const std::vector<bool> &value)
      : name_(name), value_(value), type_(Type::BOOL_ARRAY) {}

  Parameter::Parameter(const std::string &name, const std::vector<int> &value)
      : name_(name), type_(Type::INT_ARRAY)
  {
    std::vector<int64_t> converted;
    converted.reserve(value.size());
    for (int v : value)
    {
      converted.push_back(static_cast<int64_t>(v));
    }
    value_ = std::move(converted);
  }

  Parameter::Parameter(const std::string &name, const std::vector<int64_t> &value)
      : name_(name), value_(value), type_(Type::INT_ARRAY) {}

  Parameter::Parameter(const std::string &name, const std::vector<double> &value)
      : name_(name), value_(value), type_(Type::DOUBLE_ARRAY) {}

  Parameter::Parameter(const std::string &name, const std::vector<std::string> &value)
      : name_(name), value_(value), type_(Type::STRING_ARRAY) {}

  Parameter::Parameter(const std::string &name, const std::vector<const char *> &value)
      : name_(name), type_(Type::STRING_ARRAY)
  {
    std::vector<std::string> converted;
    converted.reserve(value.size());
    for (const char *s : value)
    {
      converted.emplace_back(s != nullptr ? s : "");
    }
    value_ = std::move(converted);
  }

  Parameter::Parameter(const std::string &name, const std::vector<uint8_t> &value)
      : name_(name), value_(value), type_(Type::BYTE_ARRAY) {}

  const std::string &Parameter::get_name() const { return name_; }

  bool Parameter::as_bool() const
  {
    if (type_ != Type::BOOL)
    {
      throw ParameterTypeException(PARAMETER_BOOL, type_);
    }
    return std::get<bool>(value_);
  }

  int64_t Parameter::as_int() const
  {
    if (type_ != Type::INT)
    {
      throw ParameterTypeException(PARAMETER_INTEGER, type_);
    }
    return std::get<int64_t>(value_);
  }

  double Parameter::as_double() const
  {
    if (type_ == Type::DOUBLE)
    {
      return std::get<double>(value_);
    }
    if (type_ == Type::INT)
    {
      return static_cast<double>(std::get<int64_t>(value_));
    }
    throw ParameterTypeException(PARAMETER_DOUBLE, type_);
  }

  std::string Parameter::as_string() const
  {
    // As rclcpp: only string parameters (value_to_string() formats any value).
    if (type_ != Type::STRING)
    {
      throw ParameterTypeException(PARAMETER_STRING, type_);
    }
    return std::get<std::string>(value_);
  }

  std::string Parameter::value_to_string() const
  {
    auto join = [](const auto &values, auto format) {
      std::string out = "[";
      for (size_t i = 0; i < values.size(); ++i)
      {
        if (i > 0) out += ", ";
        out += format(values[i]);
      }
      return out + "]";
    };
    switch (type_)
    {
    case PARAMETER_NOT_SET: return "not set";
    case PARAMETER_BOOL: return std::get<bool>(value_) ? "true" : "false";
    case PARAMETER_INTEGER: return std::to_string(std::get<int64_t>(value_));
    case PARAMETER_DOUBLE: return std::to_string(std::get<double>(value_));
    case PARAMETER_STRING: return std::get<std::string>(value_);
    case PARAMETER_BYTE_ARRAY:
      return join(std::get<std::vector<uint8_t>>(value_), [](uint8_t v) { return std::to_string(static_cast<unsigned>(v)); });
    case PARAMETER_BOOL_ARRAY:
      return join(std::get<std::vector<bool>>(value_), [](bool v) { return std::string(v ? "true" : "false"); });
    case PARAMETER_INTEGER_ARRAY:
      return join(std::get<std::vector<int64_t>>(value_), [](int64_t v) { return std::to_string(v); });
    case PARAMETER_DOUBLE_ARRAY:
      return join(std::get<std::vector<double>>(value_), [](double v) { return std::to_string(v); });
    case PARAMETER_STRING_ARRAY:
      return join(std::get<std::vector<std::string>>(value_), [](const std::string &v) { return v; });
    }
    return "";
  }

  std::vector<bool> Parameter::as_bool_array() const
  {
    if (type_ != Type::BOOL_ARRAY)
    {
      throw ParameterTypeException(PARAMETER_BOOL_ARRAY, type_);
    }
    return std::get<std::vector<bool>>(value_);
  }

  std::vector<int64_t> Parameter::as_integer_array() const
  {
    if (type_ != Type::INT_ARRAY)
    {
      throw ParameterTypeException(PARAMETER_INTEGER_ARRAY, type_);
    }
    return std::get<std::vector<int64_t>>(value_);
  }

  std::vector<int> Parameter::as_int32_array() const
  {
    const auto values = as_integer_array();
    return std::vector<int>(values.begin(), values.end());
  }

  std::vector<double> Parameter::as_double_array() const
  {
    if (type_ != Type::DOUBLE_ARRAY)
    {
      throw ParameterTypeException(PARAMETER_DOUBLE_ARRAY, type_);
    }
    return std::get<std::vector<double>>(value_);
  }

  std::vector<std::string> Parameter::as_string_array() const
  {
    if (type_ != Type::STRING_ARRAY)
    {
      throw ParameterTypeException(PARAMETER_STRING_ARRAY, type_);
    }
    return std::get<std::vector<std::string>>(value_);
  }

  std::vector<uint8_t> Parameter::as_byte_array() const
  {
    if (type_ != Type::BYTE_ARRAY)
    {
      throw ParameterTypeException(PARAMETER_BYTE_ARRAY, type_);
    }
    return std::get<std::vector<uint8_t>>(value_);
  }

  std::string get_params_file_path(int argc, char *argv[])
  {
    if (argv == nullptr || argc <= 1)
    {
      return "";
    }
    for (int i = 1; i < argc; ++i)
    {
      if (argv[i] == nullptr) continue;
      const std::string arg(argv[i]);
      if ((arg == "--params-file" || arg == "--param-file") && i + 1 < argc && argv[i + 1] != nullptr)
      {
        return std::string(argv[i + 1]);
      }
    }
    return "";
  }

  bool find_parameter_override(
      const std::vector<Parameter> &option_overrides,
      const std::string &fully_qualified_name,
      const std::string &node_name,
      const std::string &parameter_name,
      Parameter &out)
  {
    for (const auto &param : option_overrides)
    {
      if (param.get_name() == parameter_name)
      {
        out = param;
        return true;
      }
    }
    std::lock_guard<std::mutex> lock(node_parameters_mutex);
    for (const std::string &key : {fully_qualified_name, node_name, std::string("/**")})
    {
      auto node_it = node_parameters.find(key);
      if (node_it == node_parameters.end()) continue;
      auto param_it = node_it->second.find(parameter_name);
      if (param_it == node_it->second.end()) continue;
      out = param_it->second;
      return true;
    }
    return false;
  }

  // -------------------------------------------------------------------------
  // Logger implementation
  // -------------------------------------------------------------------------
  void log(LogLevel level, const char *format, ...)
  {
    // Match the registry and console mutex lifetime for logging during static teardown.
    static const Logger *const unnamed = new Logger("");
    if (!unnamed->is_enabled_for(level)) return;
    va_list args;
    va_start(args, format);
    format_and_print_log(level, nullptr, format, args);
    va_end(args);
  }

  void Logger::log(LogLevel level, const char *format, ...) const
  {
    if (!is_enabled_for(level)) return;
    va_list args;
    va_start(args, format);
    format_and_print_log(level, &entry_->name, format, args);
    va_end(args);
  }

  // -------------------------------------------------------------------------
  // Time / Duration / Clock implementation
  // -------------------------------------------------------------------------
#include "time_duration.inc"

  Clock::Clock(ClockType type)
      : type_(type),
        ros_state_(LWRCL_HAS_CLOCK_OVERRIDE && type == ClockType::ROS_TIME ? std::make_shared<detail::RosTimeState>() : nullptr)
  {
  }

  Time Clock::now() const
  {
    switch (type_)
    {
    case ClockType::ROS_TIME:
      if (ros_state_ && ros_state_->active.load(std::memory_order_acquire))
      {
        return Time(ros_state_->nanoseconds.load(std::memory_order_acquire), type_);
      }
      return Time(std::chrono::duration_cast<std::chrono::nanoseconds>(
                      std::chrono::system_clock::now().time_since_epoch())
                      .count(),
                  type_);
    case ClockType::SYSTEM_TIME:
      return Time(std::chrono::duration_cast<std::chrono::nanoseconds>(
                      std::chrono::system_clock::now().time_since_epoch())
                      .count(),
                  type_);
    case ClockType::STEADY_TIME:
      return Time(std::chrono::duration_cast<std::chrono::nanoseconds>(
                      std::chrono::steady_clock::now().time_since_epoch())
                      .count(),
                  type_);
    default:
      throw std::runtime_error("Unsupported clock type.");
    }
  }

  Clock::ClockType Clock::get_clock_type() const { return type_; }

  bool Clock::ros_time_is_active() const
  {
    return ros_state_ && ros_state_->active.load(std::memory_order_acquire);
  }

  bool Clock::started() const { return now().nanoseconds() != 0; }

  bool Clock::sleep_until(const Time &until)
  {
    return sleep_until_impl(until, source_generation());
  }

  bool Clock::sleep_until_impl(const Time &until, uint64_t source)
  {
    if (until.get_clock_type() != type_)
      throw std::runtime_error("cannot sleep until a time from a different clock");
    const auto slice = std::chrono::nanoseconds(std::chrono::milliseconds(10));
    while (ok())
    {
      const Time current = now();
      if (source_generation() != source) return false;
      if (current >= until) return true;
      if (ros_state_)
      {
        // Wake on a time-source change even if /clock is currently disabled.
        std::unique_lock<std::mutex> lock(ros_state_->mutex);
        if (source_generation() != source) return false;
        const auto delay = ros_time_is_active() ? slice :
            std::min(slice, std::chrono::nanoseconds((until - current).nanoseconds()));
        ros_state_->cv.wait_for(lock, delay, [this, source, &until]() {
          return source_generation() != source ||
                 (ros_time_is_active() &&
                  ros_state_->nanoseconds.load(std::memory_order_acquire) >= until.nanoseconds());
        });
      }
      else
      {
        std::this_thread::sleep_for(std::min(slice, std::chrono::nanoseconds((until - current).nanoseconds())));
      }
    }
    return false;
  }

  bool Clock::sleep_for(const Duration &rel)
  {
    const auto source = source_generation();
    return sleep_until_impl(now() + rel, source);
  }

  bool Clock::wait_until_started()
  {
    return started() || sleep_until(Time(1, type_));
  }

  bool Clock::wait_until_started(const Duration &timeout, const Duration &wait_tick_ns)
  {
    using namespace std::chrono;
    const auto start = steady_clock::now();
    const auto limit = nanoseconds(timeout.nanoseconds());
    const auto tick = nanoseconds(wait_tick_ns.nanoseconds() > 0 ? wait_tick_ns.nanoseconds() : 10000000);
    while (!started())
    {
      const auto elapsed = duration_cast<nanoseconds>(steady_clock::now() - start);
      if (!ok() || elapsed >= limit) return started();
      const auto delay = std::min(tick, limit - elapsed);
      if (ros_state_)
      {
        std::unique_lock<std::mutex> lock(ros_state_->mutex);
        ros_state_->cv.wait_for(lock, std::min(delay, nanoseconds(milliseconds(10))), [this] { return started(); });
      }
      else
      {
        std::this_thread::sleep_for(delay);
      }
    }
    return true;
  }

  void Clock::set_ros_time_update_callback(std::function<void()> callback)
  {
    if (!ros_state_)
    {
      return;
    }
    std::lock_guard<std::mutex> lock(ros_state_->mutex);
    ros_state_->on_update = std::move(callback);
  }

  // -------------------------------------------------------------------------
  // Rate / WallRate implementation
  // -------------------------------------------------------------------------
#include "rate.inc"
} // namespace lwrcl
