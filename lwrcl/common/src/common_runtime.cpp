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
    std::mutex &logger_mutex()
    {
      static std::mutex mtx;
      return mtx;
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
      default:
        msg << "[Unknown log level] [" << timestamp_buf << "." << std::setfill('0') << std::setw(3)
            << ms.count() << "] ";
        break;
      }

      if (node_name != nullptr)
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
      default: break;
      }
      const std::string tag = node_name != nullptr ? *node_name : std::string("lwrcl");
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
  Parameter::Parameter() : name_(), value_(std::monostate{}), type_(Type::UNKNOWN) {}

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
      throw std::runtime_error("Parameter is not a bool");
    }
    return std::get<bool>(value_);
  }

  int64_t Parameter::as_int() const
  {
    if (type_ != Type::INT)
    {
      throw std::runtime_error("Parameter is not an int");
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
    throw std::runtime_error("Parameter is not a double");
  }

  std::string Parameter::as_string() const
  {
    switch (type_)
    {
    case Type::STRING:
      return std::get<std::string>(value_);
    case Type::BOOL:
      return std::get<bool>(value_) ? "true" : "false";
    case Type::INT:
      return std::to_string(std::get<int64_t>(value_));
    case Type::DOUBLE:
    {
      std::ostringstream oss;
      oss << std::setprecision(std::numeric_limits<double>::max_digits10)
          << std::get<double>(value_);
      return oss.str();
    }
    case Type::BOOL_ARRAY:
    {
      std::ostringstream oss;
      const auto &vec = std::get<std::vector<bool>>(value_);
      for (size_t i = 0; i < vec.size(); ++i)
      {
        if (i > 0) oss << ",";
        oss << (vec[i] ? "true" : "false");
      }
      return oss.str();
    }
    case Type::INT_ARRAY:
    {
      std::ostringstream oss;
      const auto &vec = std::get<std::vector<int64_t>>(value_);
      for (size_t i = 0; i < vec.size(); ++i)
      {
        if (i > 0) oss << ",";
        oss << vec[i];
      }
      return oss.str();
    }
    case Type::DOUBLE_ARRAY:
    {
      std::ostringstream oss;
      oss << std::setprecision(std::numeric_limits<double>::max_digits10);
      const auto &vec = std::get<std::vector<double>>(value_);
      for (size_t i = 0; i < vec.size(); ++i)
      {
        if (i > 0) oss << ",";
        oss << vec[i];
      }
      return oss.str();
    }
    case Type::STRING_ARRAY:
    {
      std::ostringstream oss;
      const auto &vec = std::get<std::vector<std::string>>(value_);
      for (size_t i = 0; i < vec.size(); ++i)
      {
        if (i > 0) oss << ",";
        oss << vec[i];
      }
      return oss.str();
    }
    case Type::BYTE_ARRAY:
    {
      std::ostringstream oss;
      const auto &vec = std::get<std::vector<uint8_t>>(value_);
      for (size_t i = 0; i < vec.size(); ++i)
      {
        if (i > 0) oss << ",";
        oss << static_cast<unsigned int>(vec[i]);
      }
      return oss.str();
    }
    case Type::UNKNOWN:
    default:
      return "";
    }
  }

  std::vector<bool> Parameter::as_bool_array() const
  {
    if (type_ != Type::BOOL_ARRAY)
    {
      throw std::runtime_error("Parameter is not a bool array");
    }
    return std::get<std::vector<bool>>(value_);
  }

  std::vector<int> Parameter::as_integer_array() const
  {
    if (type_ != Type::INT_ARRAY)
    {
      throw std::runtime_error("Parameter is not an int array");
    }
    const auto &src = std::get<std::vector<int64_t>>(value_);
    std::vector<int> result;
    result.reserve(src.size());
    for (int64_t v : src)
    {
      result.push_back(static_cast<int>(v));
    }
    return result;
  }

  std::vector<int64_t> Parameter::as_int64_array() const
  {
    if (type_ != Type::INT_ARRAY)
    {
      throw std::runtime_error("Parameter is not an int array");
    }
    return std::get<std::vector<int64_t>>(value_);
  }

  std::vector<double> Parameter::as_double_array() const
  {
    if (type_ != Type::DOUBLE_ARRAY)
    {
      throw std::runtime_error("Parameter is not a double array");
    }
    return std::get<std::vector<double>>(value_);
  }

  std::vector<std::string> Parameter::as_string_array() const
  {
    if (type_ != Type::STRING_ARRAY)
    {
      throw std::runtime_error("Parameter is not a string array");
    }
    return std::get<std::vector<std::string>>(value_);
  }

  std::vector<uint8_t> Parameter::as_byte_array() const
  {
    if (type_ != Type::BYTE_ARRAY)
    {
      throw std::runtime_error("Parameter is not a byte array");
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

  // -------------------------------------------------------------------------
  // Logger implementation
  // -------------------------------------------------------------------------
  void log(LogLevel level, const char *format, ...)
  {
    va_list args;
    va_start(args, format);
    format_and_print_log(level, nullptr, format, args);
    va_end(args);
  }

  Logger::Logger(const std::string &node_name) : node_name_(node_name) {}

  void Logger::log(LogLevel level, const char *format, ...) const
  {
    va_list args;
    va_start(args, format);
    format_and_print_log(level, &node_name_, format, args);
    va_end(args);
  }

  // -------------------------------------------------------------------------
  // Time / Duration / Clock implementation
  // -------------------------------------------------------------------------
  Time::Time() : nanoseconds_(0) {}
  Time::Time(int64_t nanoseconds) : nanoseconds_(nanoseconds) {}
  Time::Time(int32_t seconds, uint32_t nanoseconds)
      : nanoseconds_(static_cast<int64_t>(seconds) * 1000000000LL + static_cast<int64_t>(nanoseconds)) {}
  int64_t Time::nanoseconds() const { return nanoseconds_; }
  double Time::seconds() const { return static_cast<double>(nanoseconds_) * 1e-9; }
  Time Time::operator+(const Duration &rhs) const { return Time(nanoseconds_ + rhs.nanoseconds()); }
  Time Time::operator-(const Duration &rhs) const { return Time(nanoseconds_ - rhs.nanoseconds()); }
  Duration Time::operator-(const Time &rhs) const { return Duration(nanoseconds_ - rhs.nanoseconds()); }
  bool Time::operator==(const Time &rhs) const { return nanoseconds_ == rhs.nanoseconds_; }
  bool Time::operator!=(const Time &rhs) const { return !(*this == rhs); }
  bool Time::operator<(const Time &rhs) const { return nanoseconds_ < rhs.nanoseconds_; }
  bool Time::operator<=(const Time &rhs) const { return nanoseconds_ <= rhs.nanoseconds_; }
  bool Time::operator>(const Time &rhs) const { return nanoseconds_ > rhs.nanoseconds_; }
  bool Time::operator>=(const Time &rhs) const { return nanoseconds_ >= rhs.nanoseconds_; }

  Duration::Duration() : nanoseconds_(0) {}
  Duration::Duration(int64_t nanoseconds) : nanoseconds_(nanoseconds) {}
  Duration::Duration(int32_t seconds, uint32_t nanoseconds)
      : nanoseconds_(static_cast<int64_t>(seconds) * 1000000000LL + static_cast<int64_t>(nanoseconds)) {}
  int64_t Duration::nanoseconds() const { return nanoseconds_; }
  double Duration::seconds() const { return static_cast<double>(nanoseconds_) * 1e-9; }
  Duration Duration::operator+(const Duration &rhs) const { return Duration(nanoseconds_ + rhs.nanoseconds()); }
  Duration Duration::operator-(const Duration &rhs) const { return Duration(nanoseconds_ - rhs.nanoseconds()); }
  bool Duration::operator==(const Duration &rhs) const { return nanoseconds_ == rhs.nanoseconds_; }
  bool Duration::operator!=(const Duration &rhs) const { return !(*this == rhs); }
  bool Duration::operator<(const Duration &rhs) const { return nanoseconds_ < rhs.nanoseconds_; }
  bool Duration::operator<=(const Duration &rhs) const { return nanoseconds_ <= rhs.nanoseconds_; }
  bool Duration::operator>(const Duration &rhs) const { return nanoseconds_ > rhs.nanoseconds_; }
  bool Duration::operator>=(const Duration &rhs) const { return nanoseconds_ >= rhs.nanoseconds_; }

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
        return Time(ros_state_->nanoseconds.load(std::memory_order_acquire));
      }
      return Time(std::chrono::duration_cast<std::chrono::nanoseconds>(
                      std::chrono::system_clock::now().time_since_epoch())
                      .count());
    case ClockType::SYSTEM_TIME:
      return Time(std::chrono::duration_cast<std::chrono::nanoseconds>(
                      std::chrono::system_clock::now().time_since_epoch())
                      .count());
    case ClockType::STEADY_TIME:
      return Time(std::chrono::duration_cast<std::chrono::nanoseconds>(
                      std::chrono::steady_clock::now().time_since_epoch())
                      .count());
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

  void Clock::enable_ros_time_override()
  {
    if (!ros_state_)
    {
      throw std::runtime_error("ROS time override requires a ROS_TIME clock");
    }
    std::function<void()> callback;
    {
      std::lock_guard<std::mutex> lock(ros_state_->mutex);
      if (ros_state_->active.exchange(true, std::memory_order_acq_rel))
      {
        return;
      }
      // Like rclcpp: simulation time reads zero until the first /clock message.
      ros_state_->nanoseconds.store(0, std::memory_order_release);
      callback = ros_state_->on_update;
    }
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
    {
      std::lock_guard<std::mutex> lock(ros_state_->mutex);
      if (!ros_state_->active.exchange(false, std::memory_order_acq_rel))
      {
        return;
      }
      callback = ros_state_->on_update;
    }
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
    {
      std::lock_guard<std::mutex> lock(ros_state_->mutex);
      ros_state_->nanoseconds.store(time.nanoseconds(), std::memory_order_release);
      callback = ros_state_->on_update;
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
  Rate::Rate(double rate_hz, Clock::SharedPtr clock)
      : Rate(period_from_rate_hz(rate_hz), std::move(clock)) {}

  Rate::Rate(const Duration &period, Clock::SharedPtr clock)
      : period_(period),
        clock_(clock ? std::move(clock) : std::make_shared<Clock>(Clock::ClockType::SYSTEM_TIME)),
        next_time_(clock_->now())
  {
    if (period_.nanoseconds() <= 0)
    {
      throw std::invalid_argument("period must be greater than zero");
    }
  }

  bool Rate::sleep()
  {
    const auto now = clock_->now();
    if (now < next_time_)
    {
      // Clock jumped backward; anchor next interval to current time.
      next_time_ = now;
    }
    const auto next_interval = next_time_ + period_;
    if (next_interval <= now)
    {
      // Overrun: advance cleanly without double-sleeping on the next cycle.
      if (now > next_interval + period_)
      {
        next_time_ = now;
      }
      else
      {
        next_time_ = next_interval;
      }
      return false;
    }
    next_time_ = next_interval;
    if (clock_->ros_time_is_active())
    {
      return clock_->sleep_until(next_interval);
    }
    return sleep_interruptible((next_interval - now).nanoseconds());
  }

  Clock::ClockType Rate::get_type() const { return clock_->get_clock_type(); }
  void Rate::reset() { next_time_ = clock_->now(); }
  std::chrono::nanoseconds Rate::period() const { return std::chrono::nanoseconds(period_.nanoseconds()); }

  WallRate::WallRate(double rate_hz) : WallRate(period_from_rate_hz(rate_hz)) {}

  WallRate::WallRate(const Duration &period)
      : period_(period),
        clock_(std::make_shared<Clock>(Clock::ClockType::STEADY_TIME)),
        next_time_(clock_->now())
  {
    if (period_.nanoseconds() <= 0)
    {
      throw std::invalid_argument("period must be greater than zero");
    }
  }

  bool WallRate::sleep()
  {
    const auto now = clock_->now();
    if (now < next_time_)
    {
      next_time_ = now;
    }
    const auto next_interval = next_time_ + period_;
    if (next_interval <= now)
    {
      if (now > next_interval + period_)
      {
        next_time_ = now;
      }
      else
      {
        next_time_ = next_interval;
      }
      return false;
    }
    next_time_ = next_interval;
    return sleep_interruptible((next_interval - now).nanoseconds());
  }

  Clock::ClockType WallRate::get_type() const { return clock_->get_clock_type(); }
  void WallRate::reset() { next_time_ = clock_->now(); }
  std::chrono::nanoseconds WallRate::period() const { return std::chrono::nanoseconds(period_.nanoseconds()); }
} // namespace lwrcl
