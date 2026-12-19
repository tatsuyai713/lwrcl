#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>
#include "qos.hpp"

// rmw_*_status_t of rmw/events_statuses (rclcpp's QoS event info types), unless rmw is included.
#ifndef RMW__EVENTS_STATUSES__EVENTS_STATUSES_H_
#ifndef LWRCL_RMW_EVENT_STATUSES_DEFINED
#define LWRCL_RMW_EVENT_STATUSES_DEFINED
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
typedef struct rmw_qos_incompatible_event_status_s
{
  int32_t total_count;
  int32_t total_count_change;
  rmw_qos_policy_kind_t last_policy_kind;
} rmw_qos_incompatible_event_status_t;
typedef rmw_qos_incompatible_event_status_t rmw_requested_qos_incompatible_event_status_t;
typedef rmw_qos_incompatible_event_status_t rmw_offered_qos_incompatible_event_status_t;
typedef struct rmw_incompatible_type_status_s
{
  int32_t total_count;
  int32_t total_count_change;
} rmw_incompatible_type_status_t;
typedef struct rmw_liveliness_changed_status_s
{
  int32_t alive_count;
  int32_t not_alive_count;
  int32_t alive_count_change;
  int32_t not_alive_count_change;
} rmw_liveliness_changed_status_t;
typedef struct rmw_liveliness_lost_status_s
{
  int32_t total_count;
  int32_t total_count_change;
} rmw_liveliness_lost_status_t;
typedef struct rmw_matched_status_s
{
  size_t total_count;
  size_t total_count_change;
  size_t current_count;
  int32_t current_count_change;
} rmw_matched_status_t;
typedef struct rmw_message_lost_status_s
{
  size_t total_count;
  size_t total_count_change;
} rmw_message_lost_status_t;
typedef struct rmw_offered_deadline_missed_status_s
{
  int32_t total_count;
  int32_t total_count_change;
} rmw_offered_deadline_missed_status_t;
typedef struct rmw_requested_deadline_missed_status_s
{
  int32_t total_count;
  int32_t total_count_change;
} rmw_requested_deadline_missed_status_t;
#endif
#endif

namespace lwrcl
{
  // rclcpp::CallbackGroupType.
  enum class CallbackGroupType
  {
    MutuallyExclusive,
    Reentrant
  };

  class CallbackGroup;

  namespace detail
  {
    // Who is dispatching on this thread. Set by the executors (see executors.inc); the defaults
    // are what lwrcl::spin(node) and a node's own spin loop use.
    struct DispatchContext
    {
      const void *executor = nullptr;  // executor running this thread (owner of manually added groups)
      bool node_level = true;          // runs the node's default group and automatically added groups
      bool try_lock = false;           // MultiThreadedExecutor: skip a busy MutuallyExclusive group
      bool skipped = false;            // set when a callback was skipped because its group was busy
    };
    inline DispatchContext &dispatch_context()
    {
      static thread_local DispatchContext context;
      return context;
    }
    // Number of threads that dispatch with a non-default context. While 0, a callback of a node's
    // default group runs without looking at the thread-local context (the common, hot case).
    inline std::atomic<int> &dispatch_filters()
    {
      static std::atomic<int> count{0};
      return count;
    }
  } // namespace detail

  // rclcpp::CallbackGroup.
  // MutuallyExclusive: the group's callbacks never run at the same time (they share one mutex; the
  // default group of a node shares the node's mutex, as before). Reentrant: callbacks of the group
  // take no lock, so a MultiThreadedExecutor runs them in parallel (also one subscription's
  // callback with itself). A group created with automatically_add_to_executor_with_node = false
  // runs only once it was added to an executor with add_callback_group(). Subscription, timer and
  // service callbacks follow their group; client response callbacks run on the middleware thread.
  class CallbackGroup
  {
  public:
    using SharedPtr = std::shared_ptr<CallbackGroup>;
    using WeakPtr = std::weak_ptr<CallbackGroup>;

    explicit CallbackGroup(CallbackGroupType group_type, bool automatically_add_to_executor_with_node = true)
        : type_(group_type), automatically_add_to_executor_with_node_(automatically_add_to_executor_with_node),
          mutex_(group_type == CallbackGroupType::MutuallyExclusive ? std::make_shared<std::mutex>() : nullptr)
    {
    }
    // rclcpp's (type, context, automatically_add) form: the context is not used.
    template <typename ContextWeakPtr,
              typename = std::enable_if_t<!std::is_convertible<ContextWeakPtr, bool>::value>>
    CallbackGroup(CallbackGroupType group_type, ContextWeakPtr /*context*/,
                  bool automatically_add_to_executor_with_node = true)
        : CallbackGroup(group_type, automatically_add_to_executor_with_node)
    {
    }

    CallbackGroup(const CallbackGroup &) = delete;
    CallbackGroup &operator=(const CallbackGroup &) = delete;

    CallbackGroupType type() const { return type_; }
    bool automatically_add_to_executor_with_node() const { return automatically_add_to_executor_with_node_; }
    // True unless a MutuallyExclusive group is running one of its callbacks.
    bool can_be_taken_from() const
    {
      if (!mutex_) return true;
      if (!mutex_->try_lock()) return false;
      mutex_->unlock();
      return true;
    }
    std::atomic_bool &get_associated_with_executor_atomic() { return associated_with_executor_; }
    // rclcpp::CallbackGroup::size(): the number of entities (subscriptions, timers, services)
    // created in the group.
    size_t size() const { return size_.load(std::memory_order_relaxed); }

    // LWRCL internals (used by executors and entities).
    const std::shared_ptr<std::mutex> &lwrcl_callback_mutex() const { return mutex_; }
    void lwrcl_set_owner(const void *executor) { owner_.store(executor, std::memory_order_release); }
    const void *lwrcl_owner() const { return owner_.load(std::memory_order_acquire); }
    void lwrcl_count_entity() { size_.fetch_add(1, std::memory_order_relaxed); }
    // Whether a callback of this group may run on the calling thread.
    bool lwrcl_may_run_here() const
    {
      const auto &context = detail::dispatch_context();
      const void *owner = owner_.load(std::memory_order_acquire);
      if (owner) return owner == context.executor;
      return automatically_add_to_executor_with_node_ && context.node_level;
    }

  private:
    CallbackGroupType type_;
    bool automatically_add_to_executor_with_node_;
    std::shared_ptr<std::mutex> mutex_;
    std::atomic_bool associated_with_executor_{false};
    std::atomic<const void *> owner_{nullptr};
    std::atomic<size_t> size_{0};
  };

  namespace detail
  {
    // Whether a callback of `group` (nullptr: the node's default group) may run on this thread.
    inline bool callback_may_run(const CallbackGroup *group)
    {
      if (!group)
      {
        if (dispatch_filters().load(std::memory_order_relaxed) == 0) return true;
        return dispatch_context().node_level;
      }
      return group->lwrcl_may_run_here();
    }

    // Takes the right to run one callback of `group` on this thread: false when the group belongs
    // to another executor (or to none), or when a MultiThreadedExecutor thread finds the
    // MutuallyExclusive group busy (the callback stays pending). On true, `lock` holds `mutex`
    // (the group's or, for the default group, the node's) when there is one; with
    // lock_unfiltered = false the mutex is only taken by MultiThreadedExecutor threads.
    template <typename Mutex>
    inline bool acquire_callback(const CallbackGroup *group, const std::shared_ptr<Mutex> &mutex,
                                 std::unique_lock<Mutex> &lock, bool lock_unfiltered = true)
    {
      if (!group && dispatch_filters().load(std::memory_order_relaxed) == 0)
      {
        if (mutex && lock_unfiltered) lock = std::unique_lock<Mutex>(*mutex);
        return true;
      }
      auto &context = dispatch_context();
      if (group ? !group->lwrcl_may_run_here() : !context.node_level) return false;
      if (!mutex) return true;
      if (context.try_lock)
      {
        lock = std::unique_lock<Mutex>(*mutex, std::try_to_lock);
        if (!lock.owns_lock())
        {
          context.skipped = true;
          return false;
        }
      }
      else if (lock_unfiltered || dispatch_filters().load(std::memory_order_relaxed) != 0)
      {
        lock = std::unique_lock<Mutex>(*mutex);
      }
      return true;
    }

    // The mutex an entity created in `group` locks around its callback. nullptr group: the
    // node's default group (the node mutex).
    template <typename Mutex>
    inline std::shared_ptr<Mutex> group_mutex(const std::shared_ptr<CallbackGroup> &group,
                                              const std::shared_ptr<Mutex> &node_mutex)
    {
      if (!group) return node_mutex;
      if constexpr (std::is_same<Mutex, std::mutex>::value) return group->lwrcl_callback_mutex();
      else return node_mutex;
    }

    // RAII: dispatch context of an executor thread.
    class DispatchScope
    {
    public:
      DispatchScope(const void *executor, bool node_level, bool try_lock)
          : saved_(dispatch_context()), filtered_(!node_level || try_lock)
      {
        auto &context = dispatch_context();
        context.executor = executor;
        context.node_level = node_level;
        context.try_lock = try_lock;
        context.skipped = false;
        if (filtered_) dispatch_filters().fetch_add(1, std::memory_order_acq_rel);
      }
      ~DispatchScope()
      {
        if (filtered_) dispatch_filters().fetch_sub(1, std::memory_order_acq_rel);
        dispatch_context() = saved_;
      }
      DispatchScope(const DispatchScope &) = delete;
      DispatchScope &operator=(const DispatchScope &) = delete;

    private:
      DispatchContext saved_;
      bool filtered_;
    };

    // After a dispatch pass: true (and cleared) if a callback was skipped because its
    // MutuallyExclusive group was busy; the caller then waits at most a short time.
    inline bool take_skipped_flag()
    {
      if (dispatch_filters().load(std::memory_order_relaxed) == 0) return false;
      auto &context = dispatch_context();
      const bool skipped = context.skipped;
      context.skipped = false;
      return skipped;
    }
  } // namespace detail

  // rclcpp::IntraProcessSetting. LWRCL picks the delivery path itself (in-process, shared memory or
  // network), so the setting is accepted and has no effect.
  enum class IntraProcessSetting
  {
    Enable,
    Disable,
    NodeDefault
  };

  // rclcpp's QoS event info and callback types (event_handler.hpp).
  using QOSDeadlineRequestedInfo = rmw_requested_deadline_missed_status_t;
  using QOSDeadlineOfferedInfo = rmw_offered_deadline_missed_status_t;
  using QOSLivelinessChangedInfo = rmw_liveliness_changed_status_t;
  using QOSLivelinessLostInfo = rmw_liveliness_lost_status_t;
  using QOSMessageLostInfo = rmw_message_lost_status_t;
  using QOSOfferedIncompatibleQoSInfo = rmw_offered_qos_incompatible_event_status_t;
  using QOSRequestedIncompatibleQoSInfo = rmw_requested_qos_incompatible_event_status_t;
  using IncompatibleTypeInfo = rmw_incompatible_type_status_t;
  using MatchedInfo = rmw_matched_status_t;
  using QOSDeadlineRequestedCallbackType = std::function<void(QOSDeadlineRequestedInfo &)>;
  using QOSDeadlineOfferedCallbackType = std::function<void(QOSDeadlineOfferedInfo &)>;
  using QOSLivelinessChangedCallbackType = std::function<void(QOSLivelinessChangedInfo &)>;
  using QOSLivelinessLostCallbackType = std::function<void(QOSLivelinessLostInfo &)>;
  using QOSMessageLostCallbackType = std::function<void(QOSMessageLostInfo &)>;
  using QOSOfferedIncompatibleQoSCallbackType = std::function<void(QOSOfferedIncompatibleQoSInfo &)>;
  using QOSRequestedIncompatibleQoSCallbackType = std::function<void(QOSRequestedIncompatibleQoSInfo &)>;
  using IncompatibleTypeCallbackType = std::function<void(IncompatibleTypeInfo &)>;
  using PublisherMatchedCallbackType = std::function<void(MatchedInfo &)>;
  using SubscriptionMatchedCallbackType = std::function<void(MatchedInfo &)>;

  // rclcpp::PublisherEventCallbacks / SubscriptionEventCallbacks. Accepted; LWRCL raises none of
  // these events (deadline, liveliness, incompatible QoS/type, message lost, matched): the
  // callbacks are never called. Use get_subscription_count() / get_publisher_count() to see matches.
  struct PublisherEventCallbacks
  {
    QOSDeadlineOfferedCallbackType deadline_callback;
    QOSLivelinessLostCallbackType liveliness_callback;
    QOSOfferedIncompatibleQoSCallbackType incompatible_qos_callback;
    IncompatibleTypeCallbackType incompatible_type_callback;
    PublisherMatchedCallbackType matched_callback;
  };
  struct SubscriptionEventCallbacks
  {
    QOSDeadlineRequestedCallbackType deadline_callback;
    QOSLivelinessChangedCallbackType liveliness_callback;
    QOSRequestedIncompatibleQoSCallbackType incompatible_qos_callback;
    QOSMessageLostCallbackType message_lost_callback;
    IncompatibleTypeCallbackType incompatible_type_callback;
    SubscriptionMatchedCallbackType matched_callback;
  };

  // rclcpp::QosPolicyKind / QosOverridingOptions: accepted; LWRCL declares no QoS override
  // parameters, so the QoS given in code is used.
  enum class QosPolicyKind
  {
    AvoidRosNamespaceConventions = RMW_QOS_POLICY_AVOID_ROS_NAMESPACE_CONVENTIONS,
    Deadline = RMW_QOS_POLICY_DEADLINE,
    Depth = RMW_QOS_POLICY_DEPTH,
    Durability = RMW_QOS_POLICY_DURABILITY,
    History = RMW_QOS_POLICY_HISTORY,
    Lifespan = RMW_QOS_POLICY_LIFESPAN,
    Liveliness = RMW_QOS_POLICY_LIVELINESS,
    LivelinessLeaseDuration = RMW_QOS_POLICY_LIVELINESS_LEASE_DURATION,
    Reliability = RMW_QOS_POLICY_RELIABILITY,
    Invalid = RMW_QOS_POLICY_INVALID,
  };
  class QosOverridingOptions
  {
  public:
    QosOverridingOptions() = default;
    // The validation callback (QoS -> SetParametersResult) is kept but never called.
    template <typename Callback = std::nullptr_t>
    QosOverridingOptions(std::initializer_list<QosPolicyKind> policy_kinds, Callback validation_callback = nullptr,
                         std::string id = {})
        : policy_kinds_(policy_kinds), id_(std::move(id)), has_callback_(!is_null(validation_callback))
    {
    }
    const std::string &get_id() const { return id_; }
    const std::vector<QosPolicyKind> &get_policy_kinds() const { return policy_kinds_; }
    static QosOverridingOptions with_default_policies(std::nullptr_t = nullptr, std::string id = {})
    {
      return QosOverridingOptions({QosPolicyKind::History, QosPolicyKind::Depth, QosPolicyKind::Reliability},
                                  nullptr, std::move(id));
    }

  private:
    template <typename T>
    static bool is_null(const T &value)
    {
      if constexpr (std::is_same<T, std::nullptr_t>::value) return true;
      else if constexpr (std::is_constructible<bool, const T &>::value) return !static_cast<bool>(value);
      else return false;
    }
    std::vector<QosPolicyKind> policy_kinds_;
    std::string id_;
    bool has_callback_ = false;
  };

  // rclcpp::TopicStatisticsState.
  enum class TopicStatisticsState
  {
    Enable,
    Disable,
    NodeDefault
  };

  // rclcpp::IntraProcessBufferType: accepted.
  enum class IntraProcessBufferType
  {
    SharedPtr,
    UniquePtr,
    CallbackDefault
  };

  // rclcpp::PublisherOptionsWithAllocator / SubscriptionOptionsWithAllocator.
  // callback_group is used (see CallbackGroup); event_callbacks, qos_overriding_options and
  // topic_stats_options are accepted without effect (no QoS events, no /statistics topic).
  struct PublisherOptionsBase
  {
    IntraProcessSetting use_intra_process_comm = IntraProcessSetting::NodeDefault;
    IntraProcessBufferType intra_process_buffer_type = IntraProcessBufferType::SharedPtr;
    PublisherEventCallbacks event_callbacks;
    bool use_default_callbacks = true;
    CallbackGroup::SharedPtr callback_group = nullptr;
    QosOverridingOptions qos_overriding_options;
  };

  template <typename Allocator = std::allocator<void>>
  struct PublisherOptionsWithAllocator : public PublisherOptionsBase
  {
    std::shared_ptr<Allocator> allocator = nullptr;
    PublisherOptionsWithAllocator() {}
    explicit PublisherOptionsWithAllocator(const PublisherOptionsBase &base) : PublisherOptionsBase(base) {}
  };
  using PublisherOptions = PublisherOptionsWithAllocator<std::allocator<void>>;

  struct SubscriptionOptionsBase
  {
    SubscriptionEventCallbacks event_callbacks;
    bool use_default_callbacks = true;
    bool ignore_local_publications = false;
    CallbackGroup::SharedPtr callback_group = nullptr;
    IntraProcessSetting use_intra_process_comm = IntraProcessSetting::NodeDefault;
    IntraProcessBufferType intra_process_buffer_type = IntraProcessBufferType::CallbackDefault;
    struct TopicStatisticsOptions
    {
      TopicStatisticsState state = TopicStatisticsState::NodeDefault;
      std::string publish_topic = "/statistics";
      std::chrono::milliseconds publish_period{std::chrono::seconds(1)};
      QoS qos = QoS(10);
    };
    TopicStatisticsOptions topic_stats_options;
    QosOverridingOptions qos_overriding_options;
  };

  template <typename Allocator = std::allocator<void>>
  struct SubscriptionOptionsWithAllocator : public SubscriptionOptionsBase
  {
    std::shared_ptr<Allocator> allocator = nullptr;
    SubscriptionOptionsWithAllocator() {}
    explicit SubscriptionOptionsWithAllocator(const SubscriptionOptionsBase &base) : SubscriptionOptionsBase(base) {}
  };
  using SubscriptionOptions = SubscriptionOptionsWithAllocator<std::allocator<void>>;

  // rclcpp::ExecutorOptions. memory_strategy and max_conditions are not used. context is a
  // template parameter in spirit: LWRCL keeps one process-wide context, so it is stored only.
  struct ExecutorOptions
  {
    ExecutorOptions() = default;
    std::shared_ptr<void> context;
    size_t max_conditions = 0;
  };

  namespace detail
  {
    // The callback group of entity options (PublisherOptions, SubscriptionOptions, a group
    // pointer) or nullptr.
    inline CallbackGroup::SharedPtr group_of() { return nullptr; }
    template <typename First, typename... Rest>
    inline CallbackGroup::SharedPtr group_of(const First &first, const Rest &...rest)
    {
      if constexpr (std::is_base_of<SubscriptionOptionsBase, First>::value ||
                    std::is_base_of<PublisherOptionsBase, First>::value)
      {
        return first.callback_group;
      }
      else if constexpr (std::is_convertible<const First &, CallbackGroup::SharedPtr>::value)
      {
        return first;
      }
      else
      {
        return group_of(rest...);
      }
    }
  } // namespace detail
} // namespace lwrcl
