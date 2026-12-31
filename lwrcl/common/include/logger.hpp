#ifndef LWRCL_LOGGER_HPP_
#define LWRCL_LOGGER_HPP_

#include <atomic>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <memory>
#include <mutex>
#include "core/platform_mutex.hpp"
#include <string>
#include <type_traits>
#include <unordered_map>

// printf-style format checking, as rcutils_log() has (RCUTILS_ATTRIBUTE_PRINTF_FORMAT).
#if defined(__GNUC__) || defined(__clang__)
#define LWRCL_PRINTF_FORMAT(format_index, first_arg) __attribute__((format(printf, format_index, first_arg)))
#else
#define LWRCL_PRINTF_FORMAT(format_index, first_arg)
#endif

namespace lwrcl
{
  // Console severities. FATAL was added last so the existing values keep their meaning.
  enum LogLevel
  {
    DEBUG,
    INFO,
    WARN,
    ERROR,
    FATAL
  };

  void log(LogLevel level, const char *format, ...) LWRCL_PRINTF_FORMAT(2, 3);

  namespace detail
  {
    // rcutils severities (RCUTILS_LOG_SEVERITY_*), also the values of rclcpp::Logger::Level.
    enum : int
    {
      kSeverityUnset = 0,
      kSeverityDebug = 10,
      kSeverityInfo = 20,
      kSeverityWarn = 30,
      kSeverityError = 40,
      kSeverityFatal = 50
    };

    inline int severity_of(LogLevel level)
    {
      switch (level)
      {
      case DEBUG: return kSeverityDebug;
      case INFO: return kSeverityInfo;
      case WARN: return kSeverityWarn;
      case ERROR: return kSeverityError;
      case FATAL: return kSeverityFatal;
      }
      return kSeverityInfo;
    }

    // "debug", "INFO", "warn", "warning", "error", "fatal" or a numeric rcutils severity.
    inline bool parse_severity(const std::string &text, int &severity)
    {
      std::string lower;
      for (char c : text) lower.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
      if (lower == "debug") severity = kSeverityDebug;
      else if (lower == "info") severity = kSeverityInfo;
      else if (lower == "warn" || lower == "warning") severity = kSeverityWarn;
      else if (lower == "error") severity = kSeverityError;
      else if (lower == "fatal") severity = kSeverityFatal;
      else if (lower == "unset") severity = kSeverityUnset;
      else
      {
        char *end = nullptr;
        long value = std::strtol(lower.c_str(), &end, 10);
        if (lower.empty() || *end != '\0' || value < 0 || value > kSeverityFatal) return false;
        severity = static_cast<int>(value);
      }
      return true;
    }

    // One interned entry per logger name: get_name() pointers stay valid for the life of the
    // process (as rclcpp's do while the node lives), and the effective level is cached until any
    // level changes. The cache is one word, (generation << 8) | severity, so a reader never pairs
    // one generation with the severity computed for another.
    // Cortex-M has no 64-bit atomic runtime. A truncated cache key simply
    // stops matching after 2^24 level changes and falls back to lookup.
#if defined(__ZEPHYR__)
    using LogWord = uint32_t;
#else
    using LogWord = uint64_t;
#endif
    struct LoggerEntry
    {
      std::string name;
      mutable std::atomic<LogWord> cached{0}; // generation 0: never valid
    };

    // Severity levels, like rcutils: a default level (INFO unless LWRCL_LOG_LEVEL says otherwise)
    // and per-logger levels inherited by child loggers ("parent.child").
    class LoggingRegistry
    {
    public:
      // Never destroyed: loggers of nodes that outlive main() (namespace-scope nodes, as in the
      // rclcpp examples) still use it from their destructors at exit.
      static LoggingRegistry &instance()
      {
        static LoggingRegistry *const registry = new LoggingRegistry();
        return *registry;
      }

      const LoggerEntry *intern(const std::string &name)
      {
        std::lock_guard<PlatformMutex> lock(mutex_);
        auto &slot = entries_[name];
        if (!slot)
        {
          slot.reset(new LoggerEntry());
          slot->name = name;
        }
        return slot.get();
      }

      int effective_severity(const LoggerEntry &entry)
      {
        // The generation is read before the levels: a severity computed from newer levels may be
        // tagged with an older generation (recomputed on the next call), never the reverse.
        const uint64_t generation = generation_.load(std::memory_order_acquire);
        const uint64_t cached = entry.cached.load(std::memory_order_acquire);
        if ((cached >> 8) == generation)
        {
          return static_cast<int>(cached & 0xffu);
        }
        int severity = default_severity_.load(std::memory_order_acquire);
        if (has_levels_.load(std::memory_order_acquire))
        {
          std::lock_guard<PlatformMutex> lock(mutex_);
          severity = lookup_locked(entry.name);
        }
        entry.cached.store((generation << 8) | (static_cast<uint64_t>(severity) & 0xffu),
                           std::memory_order_release);
        return severity;
      }

      void set_level(const std::string &name, int severity)
      {
        {
          std::lock_guard<PlatformMutex> lock(mutex_);
          if (severity == kSeverityUnset) levels_.erase(name);
          else levels_[name] = severity;
          has_levels_.store(!levels_.empty(), std::memory_order_release);
        }
        generation_.fetch_add(1, std::memory_order_acq_rel);
      }

      void set_default_severity(int severity)
      {
        default_severity_.store(severity == kSeverityUnset ? kSeverityInfo : severity, std::memory_order_release);
        generation_.fetch_add(1, std::memory_order_acq_rel);
      }

      int default_severity() const { return default_severity_.load(std::memory_order_acquire); }

    private:
      LoggingRegistry()
      {
        int severity = kSeverityInfo;
        const char *env = std::getenv("LWRCL_LOG_LEVEL");
        if (env != nullptr && env[0] != '\0' && parse_severity(env, severity) && severity != kSeverityUnset)
        {
          default_severity_.store(severity, std::memory_order_relaxed);
        }
      }

      int lookup_locked(std::string name) const
      {
        while (true)
        {
          auto it = levels_.find(name);
          if (it != levels_.end()) return it->second;
          const auto dot = name.rfind('.');
          if (dot == std::string::npos) break;
          name.resize(dot);
        }
        return default_severity_.load(std::memory_order_acquire);
      }

      PlatformMutex mutex_;
      std::unordered_map<std::string, std::unique_ptr<LoggerEntry>> entries_;
      std::map<std::string, int> levels_;
      std::atomic<bool> has_levels_{false};
      std::atomic<int> default_severity_{kSeverityInfo};
      std::atomic<LogWord> generation_{1};
    };
  } // namespace detail

  class Logger
  {
  public:
    // rclcpp::Logger::Level (rcutils severities).
    enum class Level
    {
      Unset = detail::kSeverityUnset,
      Debug = detail::kSeverityDebug,
      Info = detail::kSeverityInfo,
      Warn = detail::kSeverityWarn,
      Error = detail::kSeverityError,
      Fatal = detail::kSeverityFatal
    };

    explicit Logger(const std::string &name = "")
        : entry_(detail::LoggingRegistry::instance().intern(name))
    {
    }

    // Formats and prints the message if the logger is enabled for level.
    void log(LogLevel level, const char *format, ...) const LWRCL_PRINTF_FORMAT(3, 4);

    // As rclcpp: the name stays valid for the life of the process.
    const char *get_name() const { return entry_->name.c_str(); }

    // "<name>.<suffix>", which inherits this logger's level unless it has its own.
    Logger get_child(const std::string &suffix) const
    {
      if (suffix.empty()) return *this;
      if (entry_->name.empty()) return Logger(suffix);
      return Logger(entry_->name + "." + suffix);
    }

    void set_level(Level level)
    {
      detail::LoggingRegistry::instance().set_level(entry_->name, static_cast<int>(level));
    }

    Level get_effective_level() const
    {
      return static_cast<Level>(detail::LoggingRegistry::instance().effective_severity(*entry_));
    }

    bool is_enabled_for(LogLevel level) const
    {
      return detail::severity_of(level) >= detail::LoggingRegistry::instance().effective_severity(*entry_);
    }

    bool operator==(const Logger &other) const { return entry_ == other.entry_; }
    bool operator!=(const Logger &other) const { return entry_ != other.entry_; }

  private:
    const detail::LoggerEntry *entry_;
  };

  namespace detail
  {
    // rcl's node logger name: the namespace with '.' for '/', then the node name ("/a/b", "n" -> "a.b.n").
    inline std::string node_logger_name(const std::string &ns, const std::string &name)
    {
      std::string out;
      for (char c : ns)
      {
        if (c == '/')
        {
          if (!out.empty() && out.back() != '.') out += '.';
        }
        else out += c;
      }
      if (!out.empty() && out.back() != '.') out += '.';
      if (out == ".") out.clear();
      return out + name;
    }
  } // namespace detail

  // Default level for loggers without their own level (rcutils_logging_set_default_logger_level).
  inline void set_default_logger_level(Logger::Level level)
  {
    detail::LoggingRegistry::instance().set_default_severity(static_cast<int>(level));
  }

  inline Logger::Level get_default_logger_level()
  {
    return static_cast<Logger::Level>(detail::LoggingRegistry::instance().default_severity());
  }

  // Apply "--ros-args --log-level [name:=]level" arguments (rcl syntax). Called by init().
  inline void load_log_level_arguments(int argc, char *argv[])
  {
    if (argv == nullptr) return;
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
      if (!in_ros_args || arg != "--log-level" || i + 1 >= argc || argv[i + 1] == nullptr) continue;
      const std::string value(argv[++i]);
      const auto sep = value.find(":=");
      int severity = detail::kSeverityInfo;
      if (sep == std::string::npos)
      {
        if (detail::parse_severity(value, severity)) set_default_logger_level(static_cast<Logger::Level>(severity));
      }
      else if (detail::parse_severity(value.substr(sep + 2), severity))
      {
        detail::LoggingRegistry::instance().set_level(value.substr(0, sep), severity);
      }
    }
  }

  namespace detail
  {
    // printf-style arguments must be trivially copyable: passing std::string to "%s" is a compile
    // error (as with clang and real rclcpp) instead of printing garbage. Use .c_str().
    template <typename T>
    struct is_printf_argument
        : std::integral_constant<bool, std::is_trivially_copyable<std::decay_t<T>>::value>
    {
    };

    template <typename... Args>
    struct printf_arguments_check
    {
      static_assert((is_printf_argument<Args>::value && ...),
                    "RCLCPP_* logging: printf-style arguments must be scalars or pointers "
                    "(pass std::string as .c_str())");
      char ok;
    };

    // Only named in an unevaluated operand (sizeof): the arguments are not evaluated here, and
    // sizeof of the return type instantiates printf_arguments_check, which holds the check.
    template <typename... Args>
    printf_arguments_check<Args...> check_printf_arguments(const char * /*format*/, const Args &...);
  } // namespace detail
} // namespace lwrcl

#endif // LWRCL_LOGGER_HPP_
