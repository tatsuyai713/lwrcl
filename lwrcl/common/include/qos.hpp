#ifndef LWRCL_QOS_HPP
#define LWRCL_QOS_HPP

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>

#include "clock_time_duration.hpp"

// Custom QoS history policy enumeration
enum class RMWQoSHistoryPolicy
{
  KEEP_LAST,
  KEEP_ALL,
  SYSTEM_DEFAULT,
  UNKNOWN
};

// Custom QoS reliability policy enumeration
enum class RMWQoSReliabilityPolicy
{
  BEST_EFFORT,
  RELIABLE,
  SYSTEM_DEFAULT,
  BEST_AVAILABLE,
  UNKNOWN
};

// Custom QoS durability policy enumeration
enum class RMWQoSDurabilityPolicy
{
  VOLATILE,
  TRANSIENT_LOCAL,
  SYSTEM_DEFAULT,
  BEST_AVAILABLE,
  UNKNOWN
};

// Custom QoS liveliness policy enumeration
enum class RMWQoSLivelinessPolicy
{
  AUTOMATIC,
  MANUAL_BY_TOPIC,
  SYSTEM_DEFAULT,
  BEST_AVAILABLE,
  UNKNOWN
};

// Duration structure for QoS settings (deadline, lifespan, liveliness_lease_duration)
struct RMWDuration
{
  int64_t sec = 0;
  uint32_t nsec = 0;

  static constexpr int64_t INFINITE_SEC = 0x7FFFFFFF;
  static constexpr uint32_t INFINITE_NSEC = 0xFFFFFFFF;

  RMWDuration() = default;
  RMWDuration(int64_t s, uint32_t ns) : sec(s), nsec(ns) {}

  template <typename Rep, typename Period>
  explicit RMWDuration(const std::chrono::duration<Rep, Period> &duration)
  {
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count();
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

  // As rclcpp::Duration (rclcpp's QoS getters return one): an infinite duration is
  // Duration::max(), like rclcpp::Duration::from_rmw_time(RMW_DURATION_INFINITE).
  int64_t nanoseconds() const
  {
    if (is_infinite() || sec >= 9223372036LL) return INT64_MAX;
    return sec * 1000000000LL + static_cast<int64_t>(nsec);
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
        liveliness(RMWQoSLivelinessPolicy::AUTOMATIC),
        deadline(RMWDuration::infinite()),
        lifespan(RMWDuration::infinite()),
        liveliness_lease_duration(RMWDuration::infinite()),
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
        liveliness(RMWQoSLivelinessPolicy::AUTOMATIC),
        deadline(RMWDuration::infinite()),
        lifespan(RMWDuration::infinite()),
        liveliness_lease_duration(RMWDuration::infinite()),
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

namespace lwrcl
{

  class QoSInitialization
  {
  public:
    QoSInitialization(RMWQoSHistoryPolicy history, size_t depth)
        : history_(history), depth_(depth)
    {
    }

    QoSInitialization(const QoSInitialization &) = default;
    QoSInitialization &operator=(const QoSInitialization &) = default;
    QoSInitialization(QoSInitialization &&) = default;
    QoSInitialization &operator=(QoSInitialization &&) = default;

    ~QoSInitialization() = default;

    static QoSInitialization from_rmw(const RMWQoSProfile &rmw_profile)
    {
      return QoSInitialization(rmw_profile.history, rmw_profile.depth);
    }

    RMWQoSHistoryPolicy history_;
    size_t depth_;
  };

  class QoS
  {
  public:
    enum class HistoryPolicy
    {
      KEEP_LAST,
      KEEP_ALL,
      SYSTEM_DEFAULT,
      UNKNOWN,
      KeepLast = KEEP_LAST,
      KeepAll = KEEP_ALL,
      SystemDefault = SYSTEM_DEFAULT,
      Unknown = UNKNOWN
    };

    enum class ReliabilityPolicy
    {
      BEST_EFFORT,
      RELIABLE,
      SYSTEM_DEFAULT,
      BEST_AVAILABLE,
      UNKNOWN,
      BestEffort = BEST_EFFORT,
      Reliable = RELIABLE,
      SystemDefault = SYSTEM_DEFAULT,
      BestAvailable = BEST_AVAILABLE,
      Unknown = UNKNOWN
    };

    enum class DurabilityPolicy
    {
      VOLATILE,
      TRANSIENT_LOCAL,
      SYSTEM_DEFAULT,
      BEST_AVAILABLE,
      UNKNOWN,
      Volatile = VOLATILE,
      TransientLocal = TRANSIENT_LOCAL,
      SystemDefault = SYSTEM_DEFAULT,
      BestAvailable = BEST_AVAILABLE,
      Unknown = UNKNOWN
    };

    enum class LivelinessPolicy
    {
      AUTOMATIC,
      MANUAL_BY_TOPIC,
      SYSTEM_DEFAULT,
      BEST_AVAILABLE,
      UNKNOWN,
      Automatic = AUTOMATIC,
      ManualByTopic = MANUAL_BY_TOPIC,
      SystemDefault = SYSTEM_DEFAULT,
      BestAvailable = BEST_AVAILABLE,
      Unknown = UNKNOWN
    };

    // As rclcpp, QoS(depth) is implicit ("create_publisher<T>(topic, 10)"); QoS() is LWRCL's KeepLast(10).
    QoS(size_t depth = 10) // NOLINT implicit
        : depth_(depth),
          history_(HistoryPolicy::KEEP_LAST),
          reliability_(ReliabilityPolicy::RELIABLE),
          durability_(DurabilityPolicy::VOLATILE),
          liveliness_(LivelinessPolicy::AUTOMATIC),
          deadline_(RMWDuration::infinite()),
          lifespan_(RMWDuration::infinite()),
          liveliness_lease_duration_(RMWDuration::infinite()),
          avoid_ros_namespace_conventions_(false)
    {
    }

    // Constructor from QoSInitialization (rclcpp compatible: QoS(KeepAll{}))
    QoS(const QoSInitialization &qos_init)
        : depth_(qos_init.depth_),
          history_(from_rmw(qos_init.history_)),
          reliability_(ReliabilityPolicy::RELIABLE),
          durability_(DurabilityPolicy::VOLATILE),
          liveliness_(LivelinessPolicy::AUTOMATIC),
          deadline_(RMWDuration::infinite()),
          lifespan_(RMWDuration::infinite()),
          liveliness_lease_duration_(RMWDuration::infinite()),
          avoid_ros_namespace_conventions_(false)
    {
    }

    // Constructor with HistoryPolicy and custom profile
    QoS(HistoryPolicy history, const RMWQoSProfile &custom_profile)
        : depth_(custom_profile.depth),
          history_(history),
          reliability_(from_rmw(custom_profile.reliability)),
          durability_(from_rmw(custom_profile.durability)),
          liveliness_(from_rmw(custom_profile.liveliness)),
          deadline_(custom_profile.deadline),
          lifespan_(custom_profile.lifespan),
          liveliness_lease_duration_(custom_profile.liveliness_lease_duration),
          avoid_ros_namespace_conventions_(custom_profile.avoid_ros_namespace_conventions)
    {
    }

    QoS(const QoSInitialization qos, const RMWQoSProfile &custom_profile)
        : depth_(qos.depth_),
          history_(from_rmw(qos.history_)),
          reliability_(from_rmw(custom_profile.reliability)),
          durability_(from_rmw(custom_profile.durability)),
          liveliness_(from_rmw(custom_profile.liveliness)),
          deadline_(custom_profile.deadline),
          lifespan_(custom_profile.lifespan),
          liveliness_lease_duration_(custom_profile.liveliness_lease_duration),
          avoid_ros_namespace_conventions_(custom_profile.avoid_ros_namespace_conventions)
    {
    }

    QoS(const QoS &) = default;
    QoS &operator=(const QoS &) = default;
    QoS(QoS &&) = default;
    QoS &operator=(QoS &&) = default;

    ~QoS() = default;

    // Set HistoryPolicy
    QoS &history(HistoryPolicy policy)
    {
      history_ = policy;
      return *this;
    }

    // Set HistoryPolicy to KEEP_LAST
    QoS &keep_last(size_t depth)
    {
      history_ = HistoryPolicy::KEEP_LAST;
      depth_ = depth;
      return *this;
    }

    // Set HistoryPolicy to KEEP_ALL
    QoS &keep_all()
    {
      history_ = HistoryPolicy::KEEP_ALL;
      return *this;
    }

    // Set ReliabilityPolicy
    QoS &reliability(ReliabilityPolicy policy)
    {
      reliability_ = policy;
      return *this;
    }

    // Convenience: set RELIABLE (rclcpp compatible)
    QoS &reliable()
    {
      reliability_ = ReliabilityPolicy::RELIABLE;
      return *this;
    }

    // Convenience: set BEST_EFFORT (rclcpp compatible)
    QoS &best_effort()
    {
      reliability_ = ReliabilityPolicy::BEST_EFFORT;
      return *this;
    }

    // Set DurabilityPolicy
    QoS &durability(DurabilityPolicy policy)
    {
      durability_ = policy;
      return *this;
    }

    // Convenience: set TRANSIENT_LOCAL (rclcpp compatible)
    QoS &transient_local()
    {
      durability_ = DurabilityPolicy::TRANSIENT_LOCAL;
      return *this;
    }

    // Convenience: set VOLATILE (rclcpp compatible)
    QoS &durability_volatile()
    {
      durability_ = DurabilityPolicy::VOLATILE;
      return *this;
    }

    // Set LivelinessPolicy
    QoS &liveliness(LivelinessPolicy policy)
    {
      liveliness_ = policy;
      return *this;
    }

    // Set Deadline
    template <typename Rep, typename Period>
    QoS &deadline(const std::chrono::duration<Rep, Period> &deadline)
    {
      deadline_ = RMWDuration(deadline);
      return *this;
    }

    QoS &deadline(const Duration &deadline)
    {
      deadline_ = RMWDuration(deadline);
      return *this;
    }

    // Set Lifespan
    template <typename Rep, typename Period>
    QoS &lifespan(const std::chrono::duration<Rep, Period> &lifespan)
    {
      lifespan_ = RMWDuration(lifespan);
      return *this;
    }

    QoS &lifespan(const Duration &lifespan)
    {
      lifespan_ = RMWDuration(lifespan);
      return *this;
    }

    // Set Liveliness Lease Duration
    template <typename Rep, typename Period>
    QoS &liveliness_lease_duration(const std::chrono::duration<Rep, Period> &lease_duration)
    {
      liveliness_lease_duration_ = RMWDuration(lease_duration);
      return *this;
    }

    QoS &liveliness_lease_duration(const Duration &lease_duration)
    {
      liveliness_lease_duration_ = RMWDuration(lease_duration);
      return *this;
    }

    // rclcpp's overloads taking the rmw policy values and rmw_time_t.
    QoS &history(RMWQoSHistoryPolicy policy) { history_ = from_rmw(policy); return *this; }
    QoS &reliability(RMWQoSReliabilityPolicy policy) { reliability_ = from_rmw(policy); return *this; }
    QoS &durability(RMWQoSDurabilityPolicy policy) { durability_ = from_rmw(policy); return *this; }
    QoS &liveliness(RMWQoSLivelinessPolicy policy) { liveliness_ = from_rmw(policy); return *this; }
    QoS &deadline(const RMWDuration &value) { deadline_ = value; return *this; }
    QoS &lifespan(const RMWDuration &value) { lifespan_ = value; return *this; }
    QoS &liveliness_lease_duration(const RMWDuration &value) { liveliness_lease_duration_ = value; return *this; }
    QoS &reliable_reliability() { return reliable(); }

    QoS &avoid_ros_namespace_conventions(bool avoid)
    {
      avoid_ros_namespace_conventions_ = avoid;
      return *this;
    }

    // rclcpp-compatible getters
    size_t depth() const { return depth_; }
    HistoryPolicy history() const { return history_; }
    ReliabilityPolicy reliability() const { return reliability_; }
    DurabilityPolicy durability() const { return durability_; }
    LivelinessPolicy liveliness() const { return liveliness_; }
    RMWDuration deadline() const { return deadline_; }
    RMWDuration lifespan() const { return lifespan_; }
    RMWDuration liveliness_lease_duration() const { return liveliness_lease_duration_; }
    bool avoid_ros_namespace_conventions() const { return avoid_ros_namespace_conventions_; }

    // Existing lwrcl getters (preserved for backward compatibility)
    size_t get_depth() const { return depth_; }
    // These (used by the transports) resolve SYSTEM_DEFAULT / BEST_AVAILABLE / UNKNOWN to the value
    // LWRCL uses for them: KEEP_LAST, RELIABLE, VOLATILE, AUTOMATIC.
    HistoryPolicy get_history() const { return history_ == HistoryPolicy::KEEP_ALL ? history_ : HistoryPolicy::KEEP_LAST; }
    ReliabilityPolicy get_reliability() const
    {
      return reliability_ == ReliabilityPolicy::BEST_EFFORT ? reliability_ : ReliabilityPolicy::RELIABLE;
    }
    DurabilityPolicy get_durability() const
    {
      return durability_ == DurabilityPolicy::TRANSIENT_LOCAL ? durability_ : DurabilityPolicy::VOLATILE;
    }
    LivelinessPolicy get_liveliness() const
    {
      return liveliness_ == LivelinessPolicy::MANUAL_BY_TOPIC ? liveliness_ : LivelinessPolicy::AUTOMATIC;
    }
    RMWDuration get_deadline() const { return deadline_; }
    RMWDuration get_lifespan() const { return lifespan_; }
    RMWDuration get_liveliness_lease_duration() const { return liveliness_lease_duration_; }

    // Convert to RMWQoSProfile
    RMWQoSProfile to_rmw_qos_profile() const
    {
      RMWQoSProfile profile;
      profile.depth = depth_;

      profile.history = static_cast<RMWQoSHistoryPolicy>(static_cast<int>(history_));
      profile.reliability = static_cast<RMWQoSReliabilityPolicy>(static_cast<int>(reliability_));
      profile.durability = static_cast<RMWQoSDurabilityPolicy>(static_cast<int>(durability_));
      profile.liveliness = static_cast<RMWQoSLivelinessPolicy>(static_cast<int>(liveliness_));

      profile.deadline = deadline_;
      profile.lifespan = lifespan_;
      profile.liveliness_lease_duration = liveliness_lease_duration_;
      profile.avoid_ros_namespace_conventions = avoid_ros_namespace_conventions_;

      return profile;
    }

    RMWQoSProfile get_rmw_qos_profile() const
    {
      return to_rmw_qos_profile();
    }

    bool operator==(const QoS &other) const
    {
      return depth_ == other.depth_ &&
             history_ == other.history_ &&
             reliability_ == other.reliability_ &&
             durability_ == other.durability_ &&
             liveliness_ == other.liveliness_ &&
             deadline_ == other.deadline_ &&
             lifespan_ == other.lifespan_ &&
             liveliness_lease_duration_ == other.liveliness_lease_duration_ &&
             avoid_ros_namespace_conventions_ == other.avoid_ros_namespace_conventions_;
    }

    bool operator!=(const QoS &other) const
    {
      return !(*this == other);
    }

  private:
    // The QoS and rmw enums list their values in the same order.
    static HistoryPolicy from_rmw(RMWQoSHistoryPolicy v) { return static_cast<HistoryPolicy>(static_cast<int>(v)); }
    static ReliabilityPolicy from_rmw(RMWQoSReliabilityPolicy v)
    {
      return static_cast<ReliabilityPolicy>(static_cast<int>(v));
    }
    static DurabilityPolicy from_rmw(RMWQoSDurabilityPolicy v) { return static_cast<DurabilityPolicy>(static_cast<int>(v)); }
    static LivelinessPolicy from_rmw(RMWQoSLivelinessPolicy v) { return static_cast<LivelinessPolicy>(static_cast<int>(v)); }

    size_t depth_;
    HistoryPolicy history_;
    ReliabilityPolicy reliability_;
    DurabilityPolicy durability_;
    LivelinessPolicy liveliness_;
    RMWDuration deadline_;
    RMWDuration lifespan_;
    RMWDuration liveliness_lease_duration_;
    bool avoid_ros_namespace_conventions_;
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
    SystemDefaultsQoS() : QoS(10)
    {
      reliability(ReliabilityPolicy::RELIABLE);
      durability(DurabilityPolicy::VOLATILE);
    }
    explicit SystemDefaultsQoS(const QoSInitialization &qos_init) : QoS(qos_init)
    {
      reliability(ReliabilityPolicy::RELIABLE);
      durability(DurabilityPolicy::VOLATILE);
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
    RosoutQoS() : QoS(1000)
    {
      reliability(ReliabilityPolicy::RELIABLE);
      durability(DurabilityPolicy::TRANSIENT_LOCAL);
      lifespan(std::chrono::seconds(10));
    }
    explicit RosoutQoS(const QoSInitialization &qos_init) : QoS(qos_init)
    {
      reliability(ReliabilityPolicy::RELIABLE);
      durability(DurabilityPolicy::TRANSIENT_LOCAL);
      lifespan(std::chrono::seconds(10));
    }
  };

  // rclcpp::BestAvailableQoS: keep last 10 and BEST_AVAILABLE reliability, durability and liveliness.
  // The transports use RELIABLE, VOLATILE and AUTOMATIC for it (see QoS::get_reliability()).
  class BestAvailableQoS : public QoS
  {
  public:
    BestAvailableQoS() : QoS(10)
    {
      reliability(ReliabilityPolicy::BEST_AVAILABLE);
      durability(DurabilityPolicy::BEST_AVAILABLE);
      liveliness(LivelinessPolicy::BEST_AVAILABLE);
    }
    explicit BestAvailableQoS(const QoSInitialization &qos_init) : QoS(qos_init)
    {
      reliability(ReliabilityPolicy::BEST_AVAILABLE);
      durability(DurabilityPolicy::BEST_AVAILABLE);
      liveliness(LivelinessPolicy::BEST_AVAILABLE);
    }
  };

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
    else if (unknown(pr) && sr == R::RELIABLE) warn("Publisher reliability is unknown and subscription is reliable");
    else if (pr == R::BEST_EFFORT && unknown(sr)) warn("Subscription reliability is unknown and publisher is best effort");
    if (pd == D::VOLATILE && sd == D::TRANSIENT_LOCAL) error("Volatile publisher and transient local subscription");
    else if (unknown(pd) && sd == D::TRANSIENT_LOCAL)
      warn("Publisher durability is unknown and subscription is transient local");
    else if (pd == D::VOLATILE && unknown(sd)) warn("Subscription durability is unknown and publisher is volatile");
    auto finite = [](const RMWDuration &d) { return !d.is_infinite() && !(d.sec == 0 && d.nsec == 0); };
    const auto pdl = publisher_qos.deadline(), sdl = subscription_qos.deadline();
    if (finite(sdl) && !finite(pdl)) error("Subscription has a deadline, but publisher does not");
    else if (finite(sdl) && finite(pdl) && pdl.nanoseconds() > sdl.nanoseconds())
      error("Subscription deadline is less than publisher deadline");
    if (pl == L::AUTOMATIC && sl == L::MANUAL_BY_TOPIC)
      error("Publisher's liveliness is automatic and subscription's is manual by topic");
    else if (unknown(pl) && sl == L::MANUAL_BY_TOPIC)
      warn("Publisher's liveliness is unknown and subscription's is manual by topic");
    else if (pl == L::AUTOMATIC && unknown(sl)) warn("Subscription's liveliness is unknown and publisher's is automatic");
    const auto plf = publisher_qos.liveliness_lease_duration(), slf = subscription_qos.liveliness_lease_duration();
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

  // rclcpp-compatible KeepLast / KeepAll --------------------------------
  // These are structs so that both QoS(KeepAll{}) and QoS(KeepAll()) work,
  // matching rclcpp's API.
  struct KeepLast
  {
    explicit KeepLast(size_t depth) : depth_(depth) {}
    operator QoSInitialization() const // NOLINT implicit
    {
      return QoSInitialization(RMWQoSHistoryPolicy::KEEP_LAST, depth_);
    }
    size_t depth_;
  };

  struct KeepAll
  {
    KeepAll() = default;
    operator QoSInitialization() const // NOLINT implicit
    {
      return QoSInitialization(RMWQoSHistoryPolicy::KEEP_ALL, 0);
    }
  };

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
inline const RMWQoSProfile rmw_qos_profile_best_available(
    10, RMWQoSHistoryPolicy::KEEP_LAST, RMWQoSReliabilityPolicy::BEST_AVAILABLE, RMWQoSDurabilityPolicy::BEST_AVAILABLE,
    RMWQoSLivelinessPolicy::BEST_AVAILABLE, RMWDuration(0, 0), RMWDuration(0, 0), RMWDuration(0, 0));
inline const RMWQoSProfile rmw_qos_profile_unknown(
    0, RMWQoSHistoryPolicy::UNKNOWN, RMWQoSReliabilityPolicy::UNKNOWN, RMWQoSDurabilityPolicy::UNKNOWN,
    RMWQoSLivelinessPolicy::UNKNOWN, RMWDuration(0, 0), RMWDuration(0, 0), RMWDuration(0, 0));

#endif // LWRCL_QOS_HPP
