#include "clock_time_duration.hpp"
#include "logger.hpp"
#include "parameter.hpp"
#include "qos.hpp"
#include "rate.hpp"

#include <yaml-cpp/yaml.h>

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
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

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

    Duration period_from_rate_hz(double rate_hz)
    {
      if (!std::isfinite(rate_hz) || rate_hz <= 0.0)
      {
        throw std::invalid_argument("rate_hz must be finite and greater than zero");
      }
      return Duration(std::chrono::duration<double>(1.0 / rate_hz));
    }

    bool parse_int64(const std::string &text, int64_t &value)
    {
      if (text.empty()) return false;
      char *end = nullptr;
      errno = 0;
      long long parsed = std::strtoll(text.c_str(), &end, 10);
      if (end == text.c_str() || *end != '\0' || errno == ERANGE)
      {
        return false;
      }
      value = static_cast<int64_t>(parsed);
      return true;
    }

    bool parse_double(const std::string &text, double &value)
    {
      if (text.empty()) return false;
      char *end = nullptr;
      errno = 0;
      double parsed = std::strtod(text.c_str(), &end);
      if (end == text.c_str() || *end != '\0' || errno == ERANGE)
      {
        return false;
      }
      value = parsed;
      return true;
    }

    bool parse_bool(const std::string &text, bool &value)
    {
      std::string lower = text;
      std::transform(lower.begin(), lower.end(), lower.begin(),
                     [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
      if (lower == "true" || lower == "yes" || lower == "on")
      {
        value = true;
        return true;
      }
      if (lower == "false" || lower == "no" || lower == "off")
      {
        value = false;
        return true;
      }
      return false;
    }

    Parameter make_parameter_from_yaml_scalar(const std::string &name, const YAML::Node &node)
    {
      const std::string text = node.Scalar();
      // Preserve explicitly quoted YAML strings (e.g. "123", "true") as STRING
      if (node.Tag() == "!")
      {
        return Parameter(name, text);
      }
      int64_t int_value = 0;
      if (parse_int64(text, int_value)) return Parameter(name, int_value);
      double double_value = 0.0;
      if (parse_double(text, double_value)) return Parameter(name, double_value);
      bool bool_value = false;
      if (parse_bool(text, bool_value)) return Parameter(name, bool_value);
      return Parameter(name, text);
    }

    Parameter make_parameter_from_yaml_sequence(const std::string &name, const YAML::Node &node)
    {
      if (node.size() == 0)
      {
        return Parameter(name, std::vector<std::string>{});
      }

      bool all_bool = true;
      bool all_int = true;
      bool all_double = true;
      std::vector<bool> bools;
      std::vector<int64_t> ints;
      std::vector<double> doubles;
      std::vector<std::string> strings;

      for (const auto &elem : node)
      {
        if (!elem.IsScalar())
        {
          all_bool = all_int = all_double = false;
          YAML::Emitter em;
          em << elem;
          strings.push_back(em.c_str());
          continue;
        }
        const std::string text = elem.Scalar();
        strings.push_back(text);

        if (elem.Tag() == "!")
        {
          all_bool = all_int = all_double = false;
          continue;
        }

        bool bv = false;
        if (all_bool && parse_bool(text, bv))
        {
          bools.push_back(bv);
        }
        else
        {
          all_bool = false;
        }

        int64_t iv = 0;
        if (all_int && parse_int64(text, iv))
        {
          ints.push_back(iv);
        }
        else
        {
          all_int = false;
        }

        double dv = 0.0;
        if (all_double && parse_double(text, dv))
        {
          doubles.push_back(dv);
        }
        else
        {
          all_double = false;
        }
      }

      if (all_bool) return Parameter(name, bools);
      if (all_int) return Parameter(name, ints);
      if (all_double) return Parameter(name, doubles);
      return Parameter(name, strings);
    }

    void flatten_yaml_parameters(
        const std::string &prefix,
        const YAML::Node &node,
        Parameters &out_params)
    {
      if (!node.IsMap())
      {
        return;
      }
      for (const auto &it : node)
      {
        const std::string key = it.first.as<std::string>();
        const std::string full_key = prefix.empty() ? key : (prefix + "." + key);
        const YAML::Node &val = it.second;
        if (val.IsMap())
        {
          flatten_yaml_parameters(full_key, val, out_params);
        }
        else if (val.IsSequence())
        {
          out_params[full_key] = make_parameter_from_yaml_sequence(full_key, val);
        }
        else if (val.IsScalar())
        {
          out_params[full_key] = make_parameter_from_yaml_scalar(full_key, val);
        }
      }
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

      std::ostringstream msg;
      switch (level)
      {
      case DEBUG:
        msg << "\033[0;36m[DEBUG]\033[0m [" << timestamp_buf << "." << std::setfill('0')
            << std::setw(3) << ms.count() << "] ";
        break;
      case INFO:
        msg << "\033[0;37m[INFO]\033[0m [" << timestamp_buf << "." << std::setfill('0')
            << std::setw(3) << ms.count() << "] ";
        break;
      case WARN:
        msg << "\033[0;33m[WARN]\033[0m [" << timestamp_buf << "." << std::setfill('0')
            << std::setw(3) << ms.count() << "] ";
        break;
      case ERROR:
        msg << "\033[0;31m[ERROR]\033[0m [" << timestamp_buf << "." << std::setfill('0')
            << std::setw(3) << ms.count() << "] ";
        break;
      case FATAL:
        msg << "\033[0;35m[FATAL]\033[0m [" << timestamp_buf << "." << std::setfill('0')
            << std::setw(3) << ms.count() << "] ";
        break;
      default:
        msg << "[Unknown log level] [" << timestamp_buf << "." << std::setfill('0') << std::setw(3)
            << ms.count() << "] ";
        break;
      }

      if (node_name != nullptr && !node_name->empty())
      {
        msg << "[" << *node_name << "]: ";
      }
      else
      {
        msg << ": ";
      }
      msg << formatted << '\n';

      const std::string line = msg.str();
      std::lock_guard<std::mutex> lock(logger_mutex());
      std::fwrite(line.data(), 1, line.size(), stdout);
      std::fflush(stdout);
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

    bool sleep_interruptible(int64_t sleep_ns)
    {
      if (sleep_ns <= 0)
      {
        return true;
      }
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::nanoseconds(sleep_ns);
      const auto slice = std::chrono::milliseconds(10);
      while (true)
      {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline)
        {
          return true;
        }
        auto remaining = deadline - now;
        if (remaining > slice)
        {
          std::this_thread::sleep_for(slice);
          if (!ok())
          {
            return false;
          }
        }
        else
        {
          std::this_thread::sleep_for(remaining);
          return true;
        }
      }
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

  void load_parameters(const std::string &file_path)
  {
    if (file_path.empty()) return;
    try
    {
      YAML::Node config = YAML::LoadFile(file_path);
      if (!config.IsMap())
      {
        return;
      }
      std::lock_guard<std::mutex> lock(node_parameters_mutex);
      for (const auto &it : config)
      {
        const std::string node_key = it.first.as<std::string>();
        const YAML::Node &node_section = it.second;
        if (!node_section.IsMap()) continue;
        const YAML::Node ros_params = node_section["ros__parameters"];
        if (!ros_params || !ros_params.IsMap()) continue;

        Parameters &params = node_parameters[node_key];
        flatten_yaml_parameters("", ros_params, params);
      }
    }
    catch (const std::exception &e)
    {
      std::fprintf(stderr, "Error loading parameters from '%s': %s\n", file_path.c_str(), e.what());
    }
  }

  void load_parameter_arguments(int argc, char *argv[])
  {
    if (argv == nullptr || argc <= 1)
    {
      return;
    }
    bool in_ros_args = false;
    for (int i = 1; i < argc; ++i)
    {
      if (argv[i] == nullptr) continue;
      const std::string arg(argv[i]);
      if (arg == "--ros-args")
      {
        in_ros_args = true;
        continue;
      }
      if (arg == "--")
      {
        in_ros_args = false;
        continue;
      }
      if (!in_ros_args || (arg != "-p" && arg != "--param") || i + 1 >= argc || argv[i + 1] == nullptr)
      {
        continue;
      }
      const std::string assignment(argv[++i]);
      const auto sep = assignment.find(":=");
      if (sep == std::string::npos || sep == 0)
      {
        std::fprintf(stderr, "Ignoring malformed parameter argument '%s' (expected name:=value)\n",
                     assignment.c_str());
        continue;
      }
      const std::string name = assignment.substr(0, sep);
      const std::string value = assignment.substr(sep + 2);
      try
      {
        YAML::Node wrapper(YAML::NodeType::Map);
        wrapper[name] = YAML::Load(value);
        Parameters parsed;
        flatten_yaml_parameters("", wrapper, parsed);
        std::lock_guard<std::mutex> lock(node_parameters_mutex);
        Parameters &params = node_parameters["/**"];
        for (auto &kv : parsed)
        {
          params[kv.first] = kv.second;
        }
      }
      catch (const std::exception &e)
      {
        std::fprintf(stderr, "Ignoring parameter argument '%s': %s\n", assignment.c_str(), e.what());
      }
    }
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

  void parse_parameter_arguments(const std::vector<std::string> &arguments, NodeParameters &out)
  {
    bool in_ros_args = false;
    for (size_t i = 0; i < arguments.size(); ++i)
    {
      const std::string &arg = arguments[i];
      if (arg == "--ros-args")
      {
        in_ros_args = true;
        continue;
      }
      if (arg == "--")
      {
        in_ros_args = false;
        continue;
      }
      if (!in_ros_args || i + 1 >= arguments.size()) continue;
      if (arg == "--params-file" || arg == "--param-file")
      {
        const std::string &file_path = arguments[++i];
        try
        {
          YAML::Node config = YAML::LoadFile(file_path);
          if (!config.IsMap()) continue;
          for (const auto &it : config)
          {
            const YAML::Node &node_section = it.second;
            if (!node_section.IsMap()) continue;
            const YAML::Node ros_params = node_section["ros__parameters"];
            if (!ros_params || !ros_params.IsMap()) continue;
            flatten_yaml_parameters("", ros_params, out[it.first.as<std::string>()]);
          }
        }
        catch (const std::exception &e)
        {
          throw std::invalid_argument("failed to load parameters from '" + file_path + "': " + e.what());
        }
      }
      else if (arg == "-p" || arg == "--param")
      {
        const std::string &assignment = arguments[++i];
        const auto sep = assignment.find(":=");
        if (sep == std::string::npos || sep == 0)
        {
          throw std::invalid_argument("malformed parameter argument '" + assignment + "' (expected name:=value)");
        }
        YAML::Node wrapper(YAML::NodeType::Map);
        wrapper[assignment.substr(0, sep)] = YAML::Load(assignment.substr(sep + 2));
        flatten_yaml_parameters("", wrapper, out["/**"]);
      }
    }
  }

  // -------------------------------------------------------------------------
  // Logger implementation
  // -------------------------------------------------------------------------
  void log(LogLevel level, const char *format, ...)
  {
    static const Logger unnamed("");
    if (!unnamed.is_enabled_for(level)) return;
    va_list args;
    va_start(args, format);
    format_and_print_log(level, nullptr, format, args);
    va_end(args);
  }

  void Logger::log(LogLevel level, const char *format, ...) const
  {
    if (!is_enabled_for(level)) return;
    const std::string name(get_name());
    va_list args;
    va_start(args, format);
    format_and_print_log(level, &name, format, args);
    va_end(args);
  }

  // -------------------------------------------------------------------------
  // Time / Duration / Clock implementation
  // -------------------------------------------------------------------------
#include "time_duration.inc"

  Clock::Clock(ClockType type)
      : type_(type),
        ros_state_(type == ClockType::ROS_TIME ? std::make_shared<detail::RosTimeState>() : nullptr)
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
    const auto slice = std::chrono::milliseconds(10);
    while (true)
    {
      if (!ok())
      {
        return false;
      }
      const Time current = now();
      if (current >= until)
      {
        return true;
      }
      if (ros_time_is_active())
      {
        // Simulation time only moves when /clock arrives: wait for an update
        // (or re-check shutdown and override state every slice).
        std::unique_lock<std::mutex> lock(ros_state_->mutex);
        ros_state_->cv.wait_for(lock, slice, [this, &until]() {
          return !ros_state_->active.load(std::memory_order_acquire) ||
                 ros_state_->nanoseconds.load(std::memory_order_acquire) >= until.nanoseconds();
        });
        continue;
      }
      const auto remaining = std::chrono::nanoseconds((until - current).nanoseconds());
      std::this_thread::sleep_for(remaining < slice ? remaining : std::chrono::nanoseconds(slice));
    }
  }

  bool Clock::sleep_for(const Duration &rel)
  {
    return sleep_until(now() + rel);
  }

  bool Clock::wait_until_started()
  {
    while (!started())
    {
      if (!ok()) return false;
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return true;
  }

  bool Clock::wait_until_started(const Duration &timeout, const Duration &wait_tick_ns)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::nanoseconds(timeout.nanoseconds());
    const auto tick = std::chrono::nanoseconds(wait_tick_ns.nanoseconds() > 0 ? wait_tick_ns.nanoseconds() : 10000000);
    while (!started())
    {
      if (!ok() || std::chrono::steady_clock::now() >= end) return started();
      std::this_thread::sleep_for(tick);
    }
    return true;
  }

  JumpHandler::SharedPtr Clock::create_jump_callback(JumpHandler::pre_callback_t pre_callback,
                                                     JumpHandler::post_callback_t post_callback,
                                                     const rcl_jump_threshold_t &threshold)
  {
    auto handler = std::make_shared<JumpHandler>(std::move(pre_callback), std::move(post_callback), threshold);
    if (ros_state_)
    {
      std::lock_guard<std::mutex> lock(ros_state_->mutex);
      ros_state_->jump_handlers.push_back(handler);
    }
    return handler;
  }

  namespace
  {
    int64_t system_now_ns()
    {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(
                 std::chrono::system_clock::now().time_since_epoch())
          .count();
    }

    // Runs the jump handlers around change(): pre callbacks, change, post callbacks.
    template <class Change>
    void with_jump_callbacks(detail::RosTimeState &state, const rcl_time_jump_t &jump, Change change)
    {
      const auto handlers = detail::jump_handlers_for(state, jump);
      for (const auto &h : handlers)
        if (h->pre_callback) h->pre_callback();
      change();
      for (const auto &h : handlers)
        if (h->post_callback) h->post_callback(jump);
    }
  } // namespace

  void Clock::enable_ros_time_override()
  {
    if (!ros_state_)
    {
      throw std::runtime_error("ROS time override requires a ROS_TIME clock");
    }
    std::function<void()> callback;
    if (ros_state_->active.load(std::memory_order_acquire)) return;
    rcl_time_jump_t jump;
    jump.clock_change = RCL_ROS_TIME_ACTIVATED;
    jump.delta.nanoseconds = -system_now_ns();
    bool changed = false;
    with_jump_callbacks(*ros_state_, jump, [&]() {
      std::lock_guard<std::mutex> lock(ros_state_->mutex);
      if (ros_state_->active.exchange(true, std::memory_order_acq_rel)) return;
      // Like rclcpp: simulation time reads zero until the first /clock message.
      ros_state_->nanoseconds.store(0, std::memory_order_release);
      callback = ros_state_->on_update;
      changed = true;
    });
    if (!changed) return;
    ros_state_->cv.notify_all();
    if (callback) callback();
  }

  void Clock::disable_ros_time_override()
  {
    if (!ros_state_)
    {
      return;
    }
    std::function<void()> callback;
    if (!ros_state_->active.load(std::memory_order_acquire)) return;
    rcl_time_jump_t jump;
    jump.clock_change = RCL_ROS_TIME_DEACTIVATED;
    jump.delta.nanoseconds = system_now_ns() - ros_state_->nanoseconds.load(std::memory_order_acquire);
    bool changed = false;
    with_jump_callbacks(*ros_state_, jump, [&]() {
      std::lock_guard<std::mutex> lock(ros_state_->mutex);
      if (!ros_state_->active.exchange(false, std::memory_order_acq_rel)) return;
      callback = ros_state_->on_update;
      changed = true;
    });
    if (!changed) return;
    ros_state_->cv.notify_all();
    if (callback) callback();
  }

  void Clock::set_ros_time_override(const Time &time)
  {
    if (!ros_state_)
    {
      throw std::runtime_error("ROS time override requires a ROS_TIME clock");
    }
    std::function<void()> callback;
    auto store = [&]() {
      std::lock_guard<std::mutex> lock(ros_state_->mutex);
      ros_state_->nanoseconds.store(time.nanoseconds(), std::memory_order_release);
      callback = ros_state_->on_update;
    };
    // Jumps are reported only while the override is active (as rcl), and only when a handler
    // exists, so a /clock update without handlers costs no more than before.
    bool has_handlers = false;
    {
      std::lock_guard<std::mutex> lock(ros_state_->mutex);
      has_handlers = !ros_state_->jump_handlers.empty();
    }
    if (has_handlers && ros_state_->active.load(std::memory_order_acquire))
    {
      rcl_time_jump_t jump;
      jump.clock_change = RCL_ROS_TIME_NO_CHANGE;
      jump.delta.nanoseconds = time.nanoseconds() - ros_state_->nanoseconds.load(std::memory_order_acquire);
      with_jump_callbacks(*ros_state_, jump, store);
    }
    else
    {
      store();
    }
    ros_state_->cv.notify_all();
    if (callback) callback();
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
