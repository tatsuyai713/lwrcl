#ifndef LWRCL_QOS_HPP
#define LWRCL_QOS_HPP

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <stdexcept>
#include <string>

#include "clock_time_duration.hpp"

#if !defined(RMW__EVENTS_STATUSES__EVENTS_STATUSES_H_) && !defined(LWRCL_RMW_EVENT_STATUSES_DEFINED)
typedef enum rmw_qos_policy_kind_e
{
  RMW_QOS_POLICY_INVALID = 1 << 0,
  RMW_QOS_POLICY_DURABILITY = 1 << 1,
  RMW_QOS_POLICY_DEADLINE = 1 << 2,
  RMW_QOS_POLICY_LIVELINESS = 1 << 3,
  RMW_QOS_POLICY_RELIABILITY = 1 << 4,
  RMW_QOS_POLICY_HISTORY = 1 << 5,
  RMW_QOS_POLICY_LIFESPAN = 1 << 6,
  RMW_QOS_POLICY_DEPTH = 1 << 7,
  RMW_QOS_POLICY_LIVELINESS_LEASE_DURATION = 1 << 8,
  RMW_QOS_POLICY_AVOID_ROS_NAMESPACE_CONVENTIONS = 1 << 9,
} rmw_qos_policy_kind_t;
#endif

// Match rmw/types.h. Values cross the API boundary in profiles and QoS events.
enum class RMWQoSHistoryPolicy
{
  SYSTEM_DEFAULT = 0,
  KEEP_LAST = 1,
  KEEP_ALL = 2,
  UNKNOWN = 3
};

// Custom QoS reliability policy enumeration
enum class RMWQoSReliabilityPolicy
{
  SYSTEM_DEFAULT = 0,
  RELIABLE = 1,
  BEST_EFFORT = 2,
  UNKNOWN = 3,
  BEST_AVAILABLE = 4
};

// Custom QoS durability policy enumeration
enum class RMWQoSDurabilityPolicy
{
  SYSTEM_DEFAULT = 0,
  TRANSIENT_LOCAL = 1,
  VOLATILE = 2,
  UNKNOWN = 3,
  BEST_AVAILABLE = 4
};

// Custom QoS liveliness policy enumeration
enum class RMWQoSLivelinessPolicy
{
  SYSTEM_DEFAULT = 0,
  AUTOMATIC = 1,
  MANUAL_BY_TOPIC = 3,
  UNKNOWN = 4,
  BEST_AVAILABLE = 5
};

// Duration structure for QoS settings (deadline, lifespan, liveliness_lease_duration)
struct RMWDuration
{
  int64_t sec = 0;
  uint32_t nsec = 0;

  static constexpr int64_t INFINITE_SEC = INT64_MAX / 1000000000LL;
  static constexpr uint32_t INFINITE_NSEC = INT64_MAX % 1000000000LL;

  RMWDuration() = default;
  RMWDuration(int64_t s, uint32_t ns) : sec(s), nsec(ns) {}

  template <typename Rep, typename Period>
  explicit RMWDuration(const std::chrono::duration<Rep, Period> &duration)
      : RMWDuration(lwrcl::Duration(duration)) {}

  explicit RMWDuration(const lwrcl::Duration &duration)
  {
    const int64_t ns = duration.nanoseconds();
    if (ns <= 0)
    {
      sec = 0;
      nsec = 0;
    }
    else
    {
      sec = ns / 1000000000LL;
      nsec = static_cast<uint32_t>(ns % 1000000000LL);
    }
  }

  bool is_infinite() const
  {
    return sec == INFINITE_SEC && nsec == INFINITE_NSEC;
  }

  static RMWDuration infinite()
  {
    return RMWDuration(INFINITE_SEC, INFINITE_NSEC);
  }

  bool operator==(const RMWDuration &other) const
  {
    return sec == other.sec && nsec == other.nsec;
  }

  bool operator!=(const RMWDuration &other) const
  {
    return !(*this == other);
  }

  // rmw defines infinity as the largest signed nanosecond count.
  int64_t nanoseconds() const
  {
    if (is_infinite()) return INT64_MAX;
    constexpr int64_t scale = 1000000000LL;
    // Normalize first, including non-canonical nsec values, without overflowing sec.
    if (sec > INT64_MAX / scale) return INT64_MAX;
    const int64_t seconds = sec + nsec / scale;
    const int64_t remainder = nsec % scale;
    if (seconds > INT64_MAX / scale) return INT64_MAX;
    if (seconds < INT64_MIN / scale)
    {
      if (seconds < INT64_MIN / scale - 1) return INT64_MIN;
      const int64_t offset = remainder - (scale + INT64_MIN % scale);
      return offset < 0 ? INT64_MIN : INT64_MIN + offset;
    }
    if (seconds == INT64_MAX / scale && remainder > INT64_MAX % scale) return INT64_MAX;
    return seconds * scale + remainder;
  }
  double seconds() const { return static_cast<double>(nanoseconds()) * 1e-9; }
  operator lwrcl::Duration() const { return lwrcl::Duration(nanoseconds()); } // NOLINT implicit
  template <typename DurationT>
  DurationT to_chrono() const
  {
    return std::chrono::duration_cast<DurationT>(std::chrono::nanoseconds(nanoseconds()));
  }
};

inline bool operator==(const RMWDuration &a, const lwrcl::Duration &b) { return a.nanoseconds() == b.nanoseconds(); }
inline bool operator==(const lwrcl::Duration &a, const RMWDuration &b) { return b == a; }
inline bool operator!=(const RMWDuration &a, const lwrcl::Duration &b) { return !(a == b); }
inline bool operator!=(const lwrcl::Duration &a, const RMWDuration &b) { return !(b == a); }

inline lwrcl::Duration lwrcl::Duration::from_rmw_time(const RMWDuration &duration)
{
  return lwrcl::Duration(duration.nanoseconds());
}

inline RMWDuration lwrcl::Duration::to_rmw_time() const
{
  if (nanoseconds() < 0) throw std::runtime_error("rmw_time_t cannot be negative");
  return RMWDuration(nanoseconds() / 1000000000LL, static_cast<uint32_t>(nanoseconds() % 1000000000LL));
}

// Custom QoS profile structure
struct RMWQoSProfile
{
  RMWQoSProfile()
      : depth(10),
        history(RMWQoSHistoryPolicy::KEEP_LAST),
        reliability(RMWQoSReliabilityPolicy::RELIABLE),
        durability(RMWQoSDurabilityPolicy::VOLATILE),
        liveliness(RMWQoSLivelinessPolicy::SYSTEM_DEFAULT),
        deadline(),
        lifespan(),
        liveliness_lease_duration(),
        avoid_ros_namespace_conventions(false)
  {
  }

  RMWQoSProfile(
      size_t depth,
      RMWQoSHistoryPolicy history,
      RMWQoSReliabilityPolicy reliability,
      RMWQoSDurabilityPolicy durability)
      : depth(depth),
        history(history),
        reliability(reliability),
        durability(durability),
        liveliness(RMWQoSLivelinessPolicy::SYSTEM_DEFAULT),
        deadline(),
        lifespan(),
        liveliness_lease_duration(),
        avoid_ros_namespace_conventions(false)
  {
  }

  RMWQoSProfile(
      size_t depth,
      RMWQoSHistoryPolicy history,
      RMWQoSReliabilityPolicy reliability,
      RMWQoSDurabilityPolicy durability,
      RMWQoSLivelinessPolicy liveliness,
      const RMWDuration &deadline,
      const RMWDuration &lifespan,
      const RMWDuration &liveliness_lease_duration)
      : depth(depth),
        history(history),
        reliability(reliability),
        durability(durability),
        liveliness(liveliness),
        deadline(deadline),
        lifespan(lifespan),
        liveliness_lease_duration(liveliness_lease_duration),
        avoid_ros_namespace_conventions(false)
  {
  }

  // Also accept positional initialization in rmw_qos_profile_t field order.
  RMWQoSProfile(RMWQoSHistoryPolicy history, size_t depth, RMWQoSReliabilityPolicy reliability,
                RMWQoSDurabilityPolicy durability, RMWDuration deadline, RMWDuration lifespan,
                RMWQoSLivelinessPolicy liveliness, RMWDuration lease, bool avoid_namespace)
      : RMWQoSProfile(depth, history, reliability, durability, liveliness, deadline, lifespan, lease)
  {
    avoid_ros_namespace_conventions = avoid_namespace;
  }

  RMWQoSProfile(const RMWQoSProfile &) = default;
  RMWQoSProfile &operator=(const RMWQoSProfile &) = default;
  RMWQoSProfile(RMWQoSProfile &&) = default;
  RMWQoSProfile &operator=(RMWQoSProfile &&) = default;

  ~RMWQoSProfile() = default;

  bool operator==(const RMWQoSProfile &other) const
  {
    return depth == other.depth &&
           history == other.history &&
           reliability == other.reliability &&
           durability == other.durability &&
           liveliness == other.liveliness &&
           deadline == other.deadline &&
           lifespan == other.lifespan &&
           liveliness_lease_duration == other.liveliness_lease_duration &&
           avoid_ros_namespace_conventions == other.avoid_ros_namespace_conventions;
  }

  bool operator!=(const RMWQoSProfile &other) const
  {
    return !(*this == other);
  }

  size_t depth;
  RMWQoSHistoryPolicy history;
  RMWQoSReliabilityPolicy reliability;
  RMWQoSDurabilityPolicy durability;
  RMWQoSLivelinessPolicy liveliness;
  RMWDuration deadline;
  RMWDuration lifespan;
  RMWDuration liveliness_lease_duration;
  bool avoid_ros_namespace_conventions;
};

// RMW reserves one nanosecond below infinity for discovery-dependent durations.
inline const RMWDuration RMW_QOS_DEADLINE_BEST_AVAILABLE(
    RMWDuration::INFINITE_SEC, RMWDuration::INFINITE_NSEC - 1);
inline const RMWDuration RMW_QOS_LIVELINESS_LEASE_DURATION_BEST_AVAILABLE = RMW_QOS_DEADLINE_BEST_AVAILABLE;
inline const RMWQoSProfile rmw_qos_profile_best_available(
    10, RMWQoSHistoryPolicy::KEEP_LAST, RMWQoSReliabilityPolicy::BEST_AVAILABLE, RMWQoSDurabilityPolicy::BEST_AVAILABLE,
    RMWQoSLivelinessPolicy::BEST_AVAILABLE, RMW_QOS_DEADLINE_BEST_AVAILABLE, RMWDuration{},
    RMW_QOS_LIVELINESS_LEASE_DURATION_BEST_AVAILABLE);
inline const RMWQoSProfile rcl_qos_profile_rosout_default(
    1000, RMWQoSHistoryPolicy::KEEP_LAST, RMWQoSReliabilityPolicy::RELIABLE, RMWQoSDurabilityPolicy::TRANSIENT_LOCAL,
    RMWQoSLivelinessPolicy::SYSTEM_DEFAULT, RMWDuration{}, RMWDuration(10, 0), RMWDuration{});

namespace lwrcl
{

  inline std::string qos_policy_name_from_kind(rmw_qos_policy_kind_t kind)
  {
    switch (kind)
    {
      case RMW_QOS_POLICY_DURABILITY: return "DURABILITY_QOS_POLICY";
      case RMW_QOS_POLICY_DEADLINE: return "DEADLINE_QOS_POLICY";
      case RMW_QOS_POLICY_LIVELINESS: return "LIVELINESS_QOS_POLICY";
      case RMW_QOS_POLICY_RELIABILITY: return "RELIABILITY_QOS_POLICY";
      case RMW_QOS_POLICY_HISTORY: return "HISTORY_QOS_POLICY";
      case RMW_QOS_POLICY_LIFESPAN: return "LIFESPAN_QOS_POLICY";
      default: return "INVALID_QOS_POLICY";
    }
  }

  class QoSInitialization
  {
  public:
    RMWQoSHistoryPolicy history_policy;
    size_t depth;

    // Keep the older LWRCL read accessors bound to this instance after a copy.
    const RMWQoSHistoryPolicy &history_ = history_policy;
    const size_t &depth_ = depth;

    QoSInitialization(RMWQoSHistoryPolicy history, size_t depth, bool print_depth_warning = true)
        : history_policy(history), depth(depth)
    {
      if (print_depth_warning && history == RMWQoSHistoryPolicy::KEEP_LAST && depth == 0)
        std::fputs("[WARN] KEEP_LAST depth 0 uses the system default queue depth.\n", stderr);
    }

    QoSInitialization(const QoSInitialization &other) noexcept
        : history_policy(other.history_policy), depth(other.depth) {}
    QoSInitialization &operator=(const QoSInitialization &other) noexcept
    {
      history_policy = other.history_policy;
      depth = other.depth;
      return *this;
    }

    static QoSInitialization from_rmw(const RMWQoSProfile &rmw_profile)
    {
      switch (rmw_profile.history)
      {
        case RMWQoSHistoryPolicy::KEEP_ALL:
          return {RMWQoSHistoryPolicy::KEEP_ALL, 0};
        case RMWQoSHistoryPolicy::SYSTEM_DEFAULT:
          return {RMWQoSHistoryPolicy::KEEP_LAST, rmw_profile.depth, false};
        case RMWQoSHistoryPolicy::UNKNOWN:
        case RMWQoSHistoryPolicy::KEEP_LAST:
          return {RMWQoSHistoryPolicy::KEEP_LAST, rmw_profile.depth};
        default:
          throw std::invalid_argument("Invalid RMW history policy");
      }
    }

  };

  struct KeepLast : public QoSInitialization
  {
    explicit KeepLast(size_t depth, bool print_depth_warning = true)
        : QoSInitialization(RMWQoSHistoryPolicy::KEEP_LAST, depth, print_depth_warning) {}
  };

  struct KeepAll : public QoSInitialization
  {
    KeepAll() : QoSInitialization(RMWQoSHistoryPolicy::KEEP_ALL, 0) {}
  };

  class QoS
  {
  public:
    enum class HistoryPolicy
    {
      SYSTEM_DEFAULT = static_cast<int>(RMWQoSHistoryPolicy::SYSTEM_DEFAULT),
      KEEP_LAST = static_cast<int>(RMWQoSHistoryPolicy::KEEP_LAST),
      KEEP_ALL = static_cast<int>(RMWQoSHistoryPolicy::KEEP_ALL),
      UNKNOWN = static_cast<int>(RMWQoSHistoryPolicy::UNKNOWN),
      KeepLast = KEEP_LAST,
      KeepAll = KEEP_ALL,
      SystemDefault = SYSTEM_DEFAULT,
      Unknown = UNKNOWN
    };

    enum class ReliabilityPolicy
    {
      SYSTEM_DEFAULT = static_cast<int>(RMWQoSReliabilityPolicy::SYSTEM_DEFAULT),
      RELIABLE = static_cast<int>(RMWQoSReliabilityPolicy::RELIABLE),
      BEST_EFFORT = static_cast<int>(RMWQoSReliabilityPolicy::BEST_EFFORT),
      UNKNOWN = static_cast<int>(RMWQoSReliabilityPolicy::UNKNOWN),
      BEST_AVAILABLE = static_cast<int>(RMWQoSReliabilityPolicy::BEST_AVAILABLE),
      BestEffort = BEST_EFFORT,
      Reliable = RELIABLE,
      SystemDefault = SYSTEM_DEFAULT,
      BestAvailable = BEST_AVAILABLE,
      Unknown = UNKNOWN
    };

    enum class DurabilityPolicy
    {
      SYSTEM_DEFAULT = static_cast<int>(RMWQoSDurabilityPolicy::SYSTEM_DEFAULT),
      TRANSIENT_LOCAL = static_cast<int>(RMWQoSDurabilityPolicy::TRANSIENT_LOCAL),
      VOLATILE = static_cast<int>(RMWQoSDurabilityPolicy::VOLATILE),
      UNKNOWN = static_cast<int>(RMWQoSDurabilityPolicy::UNKNOWN),
      BEST_AVAILABLE = static_cast<int>(RMWQoSDurabilityPolicy::BEST_AVAILABLE),
      Volatile = VOLATILE,
      TransientLocal = TRANSIENT_LOCAL,
      SystemDefault = SYSTEM_DEFAULT,
      BestAvailable = BEST_AVAILABLE,
      Unknown = UNKNOWN
    };

    enum class LivelinessPolicy
    {
      SYSTEM_DEFAULT = static_cast<int>(RMWQoSLivelinessPolicy::SYSTEM_DEFAULT),
      AUTOMATIC = static_cast<int>(RMWQoSLivelinessPolicy::AUTOMATIC),
      MANUAL_BY_TOPIC = static_cast<int>(RMWQoSLivelinessPolicy::MANUAL_BY_TOPIC),
      UNKNOWN = static_cast<int>(RMWQoSLivelinessPolicy::UNKNOWN),
      BEST_AVAILABLE = static_cast<int>(RMWQoSLivelinessPolicy::BEST_AVAILABLE),
      Automatic = AUTOMATIC,
      ManualByTopic = MANUAL_BY_TOPIC,
      SystemDefault = SYSTEM_DEFAULT,
      BestAvailable = BEST_AVAILABLE,
      Unknown = UNKNOWN
    };

    // As rclcpp, QoS(depth) is implicit ("create_publisher<T>(topic, 10)"); QoS() is LWRCL's KeepLast(10).
    QoS(size_t depth = 10) : QoS(KeepLast(depth)) {} // NOLINT implicit

    explicit QoS(const QoSInitialization &init, const RMWQoSProfile &profile = RMWQoSProfile())
        : profile_(profile)
    {
      profile_.depth = init.depth;
      profile_.history = init.history_policy;
    }

    QoS(HistoryPolicy history, const RMWQoSProfile &profile) : profile_(profile)
    {
      this->history(history);
    }

    QoS(const QoS &) = default;
    QoS &operator=(const QoS &) = default;
    QoS(QoS &&) = default;
    QoS &operator=(QoS &&) = default;

    ~QoS() = default;

    // Set HistoryPolicy
    QoS &history(HistoryPolicy policy)
    {
      profile_.history = static_cast<RMWQoSHistoryPolicy>(policy);
      return *this;
    }

    // Set HistoryPolicy to KEEP_LAST
    QoS &keep_last(size_t depth)
    {
      const KeepLast init(depth);
      profile_.history = init.history_policy;
      profile_.depth = init.depth;
      return *this;
    }

    // Set HistoryPolicy to KEEP_ALL
    QoS &keep_all()
    {
      profile_.history = RMWQoSHistoryPolicy::KEEP_ALL;
      profile_.depth = 0;
      return *this;
    }

    // Set ReliabilityPolicy
    QoS &reliability(ReliabilityPolicy policy)
    {
      profile_.reliability = static_cast<RMWQoSReliabilityPolicy>(policy);
      return *this;
    }

    // Convenience: set RELIABLE (rclcpp compatible)
    QoS &reliable()
    {
      profile_.reliability = RMWQoSReliabilityPolicy::RELIABLE;
      return *this;
    }

    // Convenience: set BEST_EFFORT (rclcpp compatible)
    QoS &best_effort()
    {
      profile_.reliability = RMWQoSReliabilityPolicy::BEST_EFFORT;
      return *this;
    }

    // Set DurabilityPolicy
    QoS &durability(DurabilityPolicy policy)
    {
      profile_.durability = static_cast<RMWQoSDurabilityPolicy>(policy);
      return *this;
    }

    // Convenience: set TRANSIENT_LOCAL (rclcpp compatible)
    QoS &transient_local()
    {
      profile_.durability = RMWQoSDurabilityPolicy::TRANSIENT_LOCAL;
      return *this;
    }

    // Convenience: set VOLATILE (rclcpp compatible)
    QoS &durability_volatile()
    {
      profile_.durability = RMWQoSDurabilityPolicy::VOLATILE;
      return *this;
    }

    // Set LivelinessPolicy
    QoS &liveliness(LivelinessPolicy policy)
    {
      profile_.liveliness = static_cast<RMWQoSLivelinessPolicy>(policy);
      return *this;
    }

    // Set Deadline
    template <typename Rep, typename Period>
    QoS &deadline(const std::chrono::duration<Rep, Period> &deadline)
    {
      profile_.deadline = Duration(deadline).to_rmw_time();
      return *this;
    }

    QoS &deadline(const Duration &deadline)
    {
      profile_.deadline = deadline.to_rmw_time();
      return *this;
    }

    // Set Lifespan
    template <typename Rep, typename Period>
    QoS &lifespan(const std::chrono::duration<Rep, Period> &lifespan)
    {
      profile_.lifespan = Duration(lifespan).to_rmw_time();
      return *this;
    }

    QoS &lifespan(const Duration &lifespan)
    {
      profile_.lifespan = lifespan.to_rmw_time();
      return *this;
    }

    // Set Liveliness Lease Duration
    template <typename Rep, typename Period>
    QoS &liveliness_lease_duration(const std::chrono::duration<Rep, Period> &lease_duration)
    {
      profile_.liveliness_lease_duration = Duration(lease_duration).to_rmw_time();
      return *this;
    }

    QoS &liveliness_lease_duration(const Duration &lease_duration)
    {
      profile_.liveliness_lease_duration = lease_duration.to_rmw_time();
      return *this;
    }

    // rclcpp's overloads taking the rmw policy values and rmw_time_t.
    QoS &history(RMWQoSHistoryPolicy policy) { profile_.history = policy; return *this; }
    QoS &reliability(RMWQoSReliabilityPolicy policy) { profile_.reliability = policy; return *this; }
    QoS &durability(RMWQoSDurabilityPolicy policy) { profile_.durability = policy; return *this; }
    QoS &liveliness(RMWQoSLivelinessPolicy policy) { profile_.liveliness = policy; return *this; }
    QoS &deadline(const RMWDuration &value) { profile_.deadline = value; return *this; }
    QoS &lifespan(const RMWDuration &value) { profile_.lifespan = value; return *this; }
    QoS &liveliness_lease_duration(const RMWDuration &value) { profile_.liveliness_lease_duration = value; return *this; }
    QoS &reliability_best_available() { return reliability(ReliabilityPolicy::BestAvailable); }
    QoS &durability_best_available() { return durability(DurabilityPolicy::BestAvailable); }
    QoS &reliable_reliability() { return reliable(); }

    QoS &avoid_ros_namespace_conventions(bool avoid)
    {
      profile_.avoid_ros_namespace_conventions = avoid;
      return *this;
    }

    // rclcpp-compatible getters
    size_t depth() const { return profile_.depth; }
    HistoryPolicy history() const { return static_cast<HistoryPolicy>(profile_.history); }
    ReliabilityPolicy reliability() const { return static_cast<ReliabilityPolicy>(profile_.reliability); }
    DurabilityPolicy durability() const { return static_cast<DurabilityPolicy>(profile_.durability); }
    LivelinessPolicy liveliness() const { return static_cast<LivelinessPolicy>(profile_.liveliness); }
    Duration deadline() const { return Duration::from_rmw_time(profile_.deadline); }
    Duration lifespan() const { return Duration::from_rmw_time(profile_.lifespan); }
    Duration liveliness_lease_duration() const { return Duration::from_rmw_time(profile_.liveliness_lease_duration); }
    bool avoid_ros_namespace_conventions() const { return profile_.avoid_ros_namespace_conventions; }

    // LWRCL transport getters resolve unspecified policies to usable backend values.
    size_t get_depth() const
    {
      if (depth() || history() == HistoryPolicy::KEEP_ALL) return depth();
      // SystemDefaultsQoS uses KEEP_LAST and the RMW depth sentinel (0).
      return 10;
    }
    HistoryPolicy get_history() const
    {
      return history() == HistoryPolicy::KEEP_ALL ? history() : HistoryPolicy::KEEP_LAST;
    }
    ReliabilityPolicy get_reliability() const
    {
      return reliability() == ReliabilityPolicy::BEST_EFFORT ? reliability() : ReliabilityPolicy::RELIABLE;
    }
    DurabilityPolicy get_durability() const
    {
      return durability() == DurabilityPolicy::TRANSIENT_LOCAL ? durability() : DurabilityPolicy::VOLATILE;
    }
    LivelinessPolicy get_liveliness() const
    {
      return liveliness() == LivelinessPolicy::MANUAL_BY_TOPIC ? liveliness() : LivelinessPolicy::AUTOMATIC;
    }
    RMWDuration get_deadline() const { return transport_duration(profile_.deadline, true); }
    RMWDuration get_lifespan() const { return transport_duration(profile_.lifespan); }
    RMWDuration get_liveliness_lease_duration() const { return transport_duration(profile_.liveliness_lease_duration, true); }

    RMWQoSProfile to_rmw_qos_profile() const { return profile_; }
    RMWQoSProfile &get_rmw_qos_profile() { return profile_; }
    const RMWQoSProfile &get_rmw_qos_profile() const { return profile_; }

    bool operator==(const QoS &other) const { return profile_ == other.profile_; }
    bool operator!=(const QoS &other) const { return !(*this == other); }

  private:
    static RMWDuration transport_duration(RMWDuration value, bool supports_best_available = false)
    {
      if (value == RMWDuration{} || (supports_best_available && value == RMW_QOS_DEADLINE_BEST_AVAILABLE))
        return RMWDuration::infinite();
      return value;
    }

    RMWQoSProfile profile_;
  };

  using HistoryPolicy = QoS::HistoryPolicy;
  using ReliabilityPolicy = QoS::ReliabilityPolicy;
  using DurabilityPolicy = QoS::DurabilityPolicy;
  using LivelinessPolicy = QoS::LivelinessPolicy;

  // Preset QoS profiles (rclcpp compatible)
  class SensorDataQoS : public QoS
  {
  public:
    SensorDataQoS() : QoS(5)
    {
      reliability(ReliabilityPolicy::BEST_EFFORT);
      durability(DurabilityPolicy::VOLATILE);
    }
    explicit SensorDataQoS(const QoSInitialization &qos_init) : QoS(qos_init)
    {
      reliability(ReliabilityPolicy::BEST_EFFORT);
      durability(DurabilityPolicy::VOLATILE);
    }
  };

  class SystemDefaultsQoS : public QoS
  {
  public:
    SystemDefaultsQoS() : SystemDefaultsQoS(KeepLast(0, false)) {}
    explicit SystemDefaultsQoS(const QoSInitialization &qos_init) : QoS(qos_init)
    {
      reliability(ReliabilityPolicy::SYSTEM_DEFAULT);
      durability(DurabilityPolicy::SYSTEM_DEFAULT);
    }
  };

  class ServicesQoS : public QoS
  {
  public:
    ServicesQoS() : QoS(10)
    {
      reliability(ReliabilityPolicy::RELIABLE);
      durability(DurabilityPolicy::VOLATILE);
    }
    explicit ServicesQoS(const QoSInitialization &qos_init) : QoS(qos_init)
    {
      reliability(ReliabilityPolicy::RELIABLE);
      durability(DurabilityPolicy::VOLATILE);
    }
  };

  class ParametersQoS : public QoS
  {
  public:
    ParametersQoS() : QoS(1000)
    {
      reliability(ReliabilityPolicy::RELIABLE);
      durability(DurabilityPolicy::VOLATILE);
    }
    explicit ParametersQoS(const QoSInitialization &qos_init) : QoS(qos_init)
    {
      reliability(ReliabilityPolicy::RELIABLE);
      durability(DurabilityPolicy::VOLATILE);
    }
  };

  class ParameterEventsQoS : public QoS
  {
  public:
    ParameterEventsQoS() : QoS(1000)
    {
      reliability(ReliabilityPolicy::RELIABLE);
      durability(DurabilityPolicy::VOLATILE);
    }
    explicit ParameterEventsQoS(const QoSInitialization &qos_init) : QoS(qos_init)
    {
      reliability(ReliabilityPolicy::RELIABLE);
      durability(DurabilityPolicy::VOLATILE);
    }
  };

  class BestEffortQoS : public QoS
  {
  public:
    BestEffortQoS() : QoS(10)
    {
      reliability(ReliabilityPolicy::BEST_EFFORT);
    }
    explicit BestEffortQoS(const QoSInitialization &qos_init) : QoS(qos_init)
    {
      reliability(ReliabilityPolicy::BEST_EFFORT);
    }
  };

  // QoS used for /clock: keep last 1, best effort (rclcpp::ClockQoS).
  class ClockQoS : public QoS
  {
  public:
    ClockQoS() : QoS(1)
    {
      reliability(ReliabilityPolicy::BEST_EFFORT);
      durability(DurabilityPolicy::VOLATILE);
    }
    explicit ClockQoS(const QoSInitialization &qos_init) : QoS(qos_init)
    {
      reliability(ReliabilityPolicy::BEST_EFFORT);
      durability(DurabilityPolicy::VOLATILE);
    }
  };

  class ReliableQoS : public QoS
  {
  public:
    ReliableQoS() : QoS(10)
    {
      reliability(ReliabilityPolicy::RELIABLE);
    }
    explicit ReliableQoS(const QoSInitialization &qos_init) : QoS(qos_init)
    {
      reliability(ReliabilityPolicy::RELIABLE);
    }
  };

  // rclcpp::RosoutQoS: keep last 1000, reliable, transient local, lifespan 10 s.
  class RosoutQoS : public QoS
  {
  public:
    explicit RosoutQoS(const QoSInitialization &init = QoSInitialization::from_rmw(rcl_qos_profile_rosout_default))
        : QoS(init, rcl_qos_profile_rosout_default) {}
  };

  // rclcpp::BestAvailableQoS: keep last 10 and BEST_AVAILABLE reliability, durability and liveliness.
  // The transports use RELIABLE, VOLATILE and AUTOMATIC for it (see QoS::get_reliability()).
  class BestAvailableQoS : public QoS
  {
  public:
    explicit BestAvailableQoS(const QoSInitialization &init = QoSInitialization::from_rmw(rmw_qos_profile_best_available))
        : QoS(init, rmw_qos_profile_best_available) {}
  };

  namespace detail
  {
    // These DDS backends store finite seconds in int32_t. Check before
    // registering a topic or creating a reader/writer, especially on Fast DDS.
    inline void validate_dds_durations(const QoS &qos, bool publisher)
    {
      const auto check = [](RMWDuration duration, const char *policy) {
        if (!duration.is_infinite() &&
            (duration.sec < 0 || duration.sec > INT32_MAX || duration.nsec >= 1000000000u))
          throw std::invalid_argument(std::string("Invalid DDS duration for ") + policy);
      };
      check(qos.get_deadline(), "deadline");
      check(qos.get_liveliness_lease_duration(), "liveliness lease");
      if (publisher) check(qos.get_lifespan(), "lifespan");
    }

    // DDS history depth is signed 32-bit. Validate before acquiring DDS entities.
    inline int32_t dds_history_depth(const QoS &qos)
    {
      if (qos.get_history() == QoS::HistoryPolicy::KEEP_ALL) return 1;
      const auto depth = qos.get_depth();
      if (depth > INT32_MAX) throw std::invalid_argument("DDS history depth exceeds INT32_MAX");
      return static_cast<int32_t>(depth);
    }
  } // namespace detail

  // rclcpp::qos_check_compatible() (rmw_qos_profile_check_compatible's rules).
  enum class QoSCompatibility
  {
    Ok,
    Warning,
    Error
  };
  struct QoSCheckCompatibleResult
  {
    QoSCompatibility compatibility = QoSCompatibility::Ok;
    std::string reason;
  };
  inline QoSCheckCompatibleResult qos_check_compatible(const QoS &publisher_qos, const QoS &subscription_qos)
  {
    QoSCheckCompatibleResult result;
    auto error = [&](const char *why) {
      result.compatibility = QoSCompatibility::Error;
      result.reason += std::string(result.reason.empty() ? "" : " ") + "ERROR: " + why + ";";
    };
    auto warn = [&](const char *why) {
      if (result.compatibility == QoSCompatibility::Ok) result.compatibility = QoSCompatibility::Warning;
      result.reason += std::string(result.reason.empty() ? "" : " ") + "WARNING: " + why + ";";
    };
    using R = QoS::ReliabilityPolicy;
    using D = QoS::DurabilityPolicy;
    using L = QoS::LivelinessPolicy;
    const auto pr = publisher_qos.reliability(), sr = subscription_qos.reliability();
    const auto pd = publisher_qos.durability(), sd = subscription_qos.durability();
    const auto pl = publisher_qos.liveliness(), sl = subscription_qos.liveliness();
    auto unknown = [](auto v) {
      using E = decltype(v);
      return v == E::SYSTEM_DEFAULT || v == E::UNKNOWN || v == E::BEST_AVAILABLE;
    };
    if (pr == R::BEST_EFFORT && sr == R::RELIABLE) error("Best effort publisher and reliable subscription");
    else if (unknown(pr) && unknown(sr)) warn("Publisher and subscription reliability are unknown");
    else if (unknown(pr) && sr == R::RELIABLE) warn("Publisher reliability is unknown and subscription is reliable");
    else if (pr == R::BEST_EFFORT && unknown(sr)) warn("Subscription reliability is unknown and publisher is best effort");
    if (pd == D::VOLATILE && sd == D::TRANSIENT_LOCAL) error("Volatile publisher and transient local subscription");
    else if (unknown(pd) && unknown(sd)) warn("Publisher and subscription durability are unknown");
    else if (unknown(pd) && sd == D::TRANSIENT_LOCAL)
      warn("Publisher durability is unknown and subscription is transient local");
    else if (pd == D::VOLATILE && unknown(sd)) warn("Subscription durability is unknown and publisher is volatile");
    auto finite = [](const RMWDuration &d) { return !d.is_infinite() && !(d.sec == 0 && d.nsec == 0); };
    const auto pdl = publisher_qos.get_deadline(), sdl = subscription_qos.get_deadline();
    if (finite(sdl) && !finite(pdl)) error("Subscription has a deadline, but publisher does not");
    else if (finite(sdl) && finite(pdl) && pdl.nanoseconds() > sdl.nanoseconds())
      error("Subscription deadline is less than publisher deadline");
    if (pl == L::AUTOMATIC && sl == L::MANUAL_BY_TOPIC)
      error("Publisher's liveliness is automatic and subscription's is manual by topic");
    else if (unknown(pl) && unknown(sl)) warn("Publisher and subscription liveliness are unknown");
    else if (unknown(pl) && sl == L::MANUAL_BY_TOPIC)
      warn("Publisher's liveliness is unknown and subscription's is manual by topic");
    else if (pl == L::AUTOMATIC && unknown(sl)) warn("Subscription's liveliness is unknown and publisher's is automatic");
    const auto plf = publisher_qos.get_liveliness_lease_duration(), slf = subscription_qos.get_liveliness_lease_duration();
    if (finite(slf) && !finite(plf)) error("Subscription has a liveliness lease duration, but publisher does not");
    else if (finite(slf) && finite(plf) && plf.nanoseconds() > slf.nanoseconds())
      error("Subscription liveliness lease duration is less than publisher");
    return result;
  }

  extern const RMWQoSProfile rmw_qos_profile_default;
  extern const RMWQoSProfile rmw_qos_profile_sensor_data;
  extern const RMWQoSProfile rmw_qos_profile_parameters;
  extern const RMWQoSProfile rmw_qos_profile_services_default;
  extern const RMWQoSProfile rmw_qos_profile_parameter_events;

} // namespace lwrcl

// The rmw names of rmw/qos_profiles.h and rmw/types.h, as real rclcpp.hpp makes them available.
using rmw_qos_profile_t = RMWQoSProfile;
using rmw_time_t = RMWDuration;
using rmw_qos_history_policy_t = RMWQoSHistoryPolicy;
using rmw_qos_reliability_policy_t = RMWQoSReliabilityPolicy;
using rmw_qos_durability_policy_t = RMWQoSDurabilityPolicy;
using rmw_qos_liveliness_policy_t = RMWQoSLivelinessPolicy;
inline constexpr RMWQoSHistoryPolicy RMW_QOS_POLICY_HISTORY_KEEP_LAST = RMWQoSHistoryPolicy::KEEP_LAST;
inline constexpr RMWQoSHistoryPolicy RMW_QOS_POLICY_HISTORY_KEEP_ALL = RMWQoSHistoryPolicy::KEEP_ALL;
inline constexpr RMWQoSHistoryPolicy RMW_QOS_POLICY_HISTORY_SYSTEM_DEFAULT = RMWQoSHistoryPolicy::SYSTEM_DEFAULT;
inline constexpr RMWQoSHistoryPolicy RMW_QOS_POLICY_HISTORY_UNKNOWN = RMWQoSHistoryPolicy::UNKNOWN;
inline constexpr RMWQoSReliabilityPolicy RMW_QOS_POLICY_RELIABILITY_RELIABLE = RMWQoSReliabilityPolicy::RELIABLE;
inline constexpr RMWQoSReliabilityPolicy RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT = RMWQoSReliabilityPolicy::BEST_EFFORT;
inline constexpr RMWQoSReliabilityPolicy RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT = RMWQoSReliabilityPolicy::SYSTEM_DEFAULT;
inline constexpr RMWQoSReliabilityPolicy RMW_QOS_POLICY_RELIABILITY_BEST_AVAILABLE = RMWQoSReliabilityPolicy::BEST_AVAILABLE;
inline constexpr RMWQoSReliabilityPolicy RMW_QOS_POLICY_RELIABILITY_UNKNOWN = RMWQoSReliabilityPolicy::UNKNOWN;
inline constexpr RMWQoSDurabilityPolicy RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL = RMWQoSDurabilityPolicy::TRANSIENT_LOCAL;
inline constexpr RMWQoSDurabilityPolicy RMW_QOS_POLICY_DURABILITY_VOLATILE = RMWQoSDurabilityPolicy::VOLATILE;
inline constexpr RMWQoSDurabilityPolicy RMW_QOS_POLICY_DURABILITY_SYSTEM_DEFAULT = RMWQoSDurabilityPolicy::SYSTEM_DEFAULT;
inline constexpr RMWQoSDurabilityPolicy RMW_QOS_POLICY_DURABILITY_BEST_AVAILABLE = RMWQoSDurabilityPolicy::BEST_AVAILABLE;
inline constexpr RMWQoSDurabilityPolicy RMW_QOS_POLICY_DURABILITY_UNKNOWN = RMWQoSDurabilityPolicy::UNKNOWN;
inline constexpr RMWQoSLivelinessPolicy RMW_QOS_POLICY_LIVELINESS_AUTOMATIC = RMWQoSLivelinessPolicy::AUTOMATIC;
inline constexpr RMWQoSLivelinessPolicy RMW_QOS_POLICY_LIVELINESS_MANUAL_BY_TOPIC = RMWQoSLivelinessPolicy::MANUAL_BY_TOPIC;
inline constexpr RMWQoSLivelinessPolicy RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT = RMWQoSLivelinessPolicy::SYSTEM_DEFAULT;
inline constexpr RMWQoSLivelinessPolicy RMW_QOS_POLICY_LIVELINESS_BEST_AVAILABLE = RMWQoSLivelinessPolicy::BEST_AVAILABLE;
inline constexpr RMWQoSLivelinessPolicy RMW_QOS_POLICY_LIVELINESS_UNKNOWN = RMWQoSLivelinessPolicy::UNKNOWN;
inline constexpr size_t RMW_QOS_POLICY_DEPTH_SYSTEM_DEFAULT = 0;
inline const RMWDuration RMW_DURATION_INFINITE = RMWDuration::infinite();
inline const RMWDuration RMW_DURATION_UNSPECIFIED = RMWDuration(0, 0);
inline const RMWDuration RMW_QOS_DEADLINE_DEFAULT = RMWDuration(0, 0);
inline const RMWDuration RMW_QOS_LIFESPAN_DEFAULT = RMWDuration(0, 0);
inline const RMWDuration RMW_QOS_LIVELINESS_LEASE_DURATION_DEFAULT = RMWDuration(0, 0);
using lwrcl::rmw_qos_profile_default;
using lwrcl::rmw_qos_profile_sensor_data;
using lwrcl::rmw_qos_profile_parameters;
using lwrcl::rmw_qos_profile_services_default;
using lwrcl::rmw_qos_profile_parameter_events;
// The profiles rmw has and LWRCL's runtime does not define (header-only).
inline const RMWQoSProfile rmw_qos_profile_system_default(
    RMW_QOS_POLICY_DEPTH_SYSTEM_DEFAULT, RMWQoSHistoryPolicy::SYSTEM_DEFAULT, RMWQoSReliabilityPolicy::SYSTEM_DEFAULT,
    RMWQoSDurabilityPolicy::SYSTEM_DEFAULT, RMWQoSLivelinessPolicy::SYSTEM_DEFAULT, RMWDuration(0, 0), RMWDuration(0, 0),
    RMWDuration(0, 0));
inline const RMWQoSProfile rmw_qos_profile_unknown(
    0, RMWQoSHistoryPolicy::UNKNOWN, RMWQoSReliabilityPolicy::UNKNOWN, RMWQoSDurabilityPolicy::UNKNOWN,
    RMWQoSLivelinessPolicy::UNKNOWN, RMWDuration(0, 0), RMWDuration(0, 0), RMWDuration(0, 0));

#endif // LWRCL_QOS_HPP
