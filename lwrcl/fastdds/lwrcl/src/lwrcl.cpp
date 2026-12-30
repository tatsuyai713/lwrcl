#include "core/entity_snapshot.hpp"
#include "core/names.hpp"
#include "core/executor.hpp"
#include "lwrcl.hpp"
#include "runtime_features.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_set>
#include <utility>
#include <vector>

#include <unistd.h>

namespace lwrcl
{
  volatile std::sig_atomic_t s_signal_status = 0;
  std::atomic_bool global_stop_flag{false};

  namespace
  {
    // Never destroyed: ~Node() of a node that outlives main() still unregisters here.
    std::mutex &active_nodes_mutex()
    {
      static std::mutex *const mtx = new std::mutex();
      return *mtx;
    }

    std::unordered_set<Node *> &active_nodes()
    {
      static std::unordered_set<Node *> *const nodes = new std::unordered_set<Node *>();
      return *nodes;
    }

    void register_active_node(Node *node)
    {
      std::lock_guard<std::mutex> lock(active_nodes_mutex());
      active_nodes().insert(node);
    }

    void unregister_active_node(Node *node)
    {
      std::lock_guard<std::mutex> lock(active_nodes_mutex());
      active_nodes().erase(node);
    }

    void wake_all_active_nodes()
    {
      std::lock_guard<std::mutex> lock(active_nodes_mutex());
      for (Node *n : active_nodes())
      {
        if (n != nullptr)
        {
          n->stop_spin();
        }
      }
    }

    std::chrono::nanoseconds timer_wait_timeout(const std::vector<std::shared_ptr<ITimerBase>> &timers)
    {
      const auto max_wait = std::chrono::milliseconds(100);
      if (timers.empty()) return max_wait;

      auto timeout = std::chrono::duration_cast<std::chrono::nanoseconds>(max_wait);
      for (const auto &timer : timers)
      {
        const auto until_next = timer->time_until_next_call();
        if (until_next <= std::chrono::nanoseconds::zero()) return std::chrono::nanoseconds::zero();
        if (until_next == std::chrono::nanoseconds::max()) continue;
        if (until_next < timeout) timeout = until_next;
      }
      return timeout;
    }

    dds::Duration_t to_fastdds_duration(std::chrono::nanoseconds timeout)
    {
      if (timeout.count() <= 0)
      {
        return dds::Duration_t{0, 0};
      }
      const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(timeout);
      const auto nanoseconds = timeout - seconds;
      return dds::Duration_t{
          static_cast<int32_t>(seconds.count()),
          static_cast<uint32_t>(nanoseconds.count())};
    }

    bool file_exists(const char *path)
    {
      return path != nullptr && ::access(path, R_OK) == 0;
    }

    void init_fastdds_once(eprosima::fastdds::dds::DomainParticipantFactory *factory)
    {
      static std::once_flag init_flag;
      std::call_once(init_flag, [factory]() {
        eprosima::fastdds::dds::Log::SetVerbosity(eprosima::fastdds::dds::Log::Error);

        if (factory == nullptr) return;

        const char *default_profiles = std::getenv("FASTDDS_DEFAULT_PROFILES_FILE");
        if (file_exists(default_profiles))
        {
          factory->load_profiles();
          return;
        }

        // Fast-DDS v3 no longer reads legacy FASTRTPS_DEFAULT_PROFILES_FILE automatically.
        const char *legacy_profiles = std::getenv("FASTRTPS_DEFAULT_PROFILES_FILE");
        if (file_exists(legacy_profiles))
        {
          factory->load_XML_profiles_file(legacy_profiles);
          return;
        }

        static const char *profile_candidates[] = {
            "/opt/qnx/fast-dds-libs/etc/fastdds.xml",
            "/opt/fast-dds-libs/etc/fastdds.xml",
            "/opt/qnx/fast-dds/fastdds.xml",
            "/opt/fast-dds/fastdds.xml",
            "./fastdds.xml",
            "../lwrcl/fastdds/lwrcl/fastdds.xml",
            "../../lwrcl/fastdds/lwrcl/fastdds.xml",
        };

        for (const char *candidate : profile_candidates)
        {
          if (file_exists(candidate))
          {
            factory->load_XML_profiles_file(candidate);
            return;
          }
        }

        factory->load_profiles();
      });
    }
  } // namespace

  void lwrcl_signal_handler(int signal)
  {
    if (signal == SIGINT || signal == SIGTERM)
    {
      // Quiet like rclcpp: no console line on SIGINT/SIGTERM.
      global_stop_flag.store(true, std::memory_order_release);
      s_signal_status = signal;
    }
  }

  namespace executors
  {
#include "middleware_single_executor.inc"
#include "multi_executor.inc"
  } // namespace executors

  // -------------------------------------------------------------------------
  // Node constructors & factories
  // -------------------------------------------------------------------------
  Node::Node(int domain_id, const std::string &name, const std::string &ns, const NodeOptions &options)
      : closed_(false),
        factory_(eprosima::fastdds::dds::DomainParticipantFactory::get_instance()),
        participant_(nullptr),
        callback_mutex_(std::make_shared<std::mutex>()),
        clock_(std::make_shared<Clock>(Clock::ClockType::ROS_TIME)),
        name_(name),
        namespace_(core::absolute_namespace(ns)),
        node_options_(options)
  {
    init_fastdds_once(factory_);
    eprosima::fastdds::dds::DomainParticipantQos pqos;
    factory_->get_default_participant_qos(pqos);
    pqos.name(name_);

    eprosima::fastdds::dds::DomainParticipant *raw_participant =
        factory_->create_participant(static_cast<dds::DomainId_t>(domain_id), pqos);
    if (raw_participant == nullptr)
    {
      throw std::runtime_error("Failed to create FastDDS DomainParticipant");
    }
    participant_ = std::shared_ptr<eprosima::fastdds::dds::DomainParticipant>(
        raw_participant, DomainParticipantDeleter());
    start_graph("fastdds", participant_->get_domain_id());
    init_parameter_overrides();
    init_sim_time();
    start_parameter_infrastructure();
    register_active_node(this);
  }

  Node::Node(int domain_id)
      : Node(domain_id, "lwrcl_default_node", "", NodeOptions()) {}

  Node::Node(int domain_id, const std::string &name)
      : Node(domain_id, name, "", NodeOptions()) {}

  Node::Node(int domain_id, const std::string &name, const std::string &ns)
      : Node(domain_id, name, ns, NodeOptions()) {}

  Node::Node(const std::string &name)
      : Node(get_default_domain_id(), name, "", NodeOptions()) {}

  Node::Node(const std::string &name, const std::string &ns)
      : Node(get_default_domain_id(), name, ns, NodeOptions()) {}

  Node::Node(const std::string &name, const std::string &ns, const NodeOptions &options)
      : Node(get_default_domain_id(), name, ns, options) {}

  Node::Node(std::shared_ptr<eprosima::fastdds::dds::DomainParticipant> participant)
      : Node(std::move(participant), "lwrcl_default_node", "") {}

  Node::Node(std::shared_ptr<eprosima::fastdds::dds::DomainParticipant> participant, const std::string &name)
      : Node(std::move(participant), name, "") {}

  Node::Node(
      std::shared_ptr<eprosima::fastdds::dds::DomainParticipant> participant,
      const std::string &name, const std::string &ns)
      : closed_(false),
        factory_(eprosima::fastdds::dds::DomainParticipantFactory::get_instance()),
        participant_(std::move(participant)),
        callback_mutex_(std::make_shared<std::mutex>()),
        clock_(std::make_shared<Clock>(Clock::ClockType::ROS_TIME)),
        name_(name),
        namespace_(core::absolute_namespace(ns)),
        node_options_()
  {
    if (!participant_)
    {
      throw std::invalid_argument("DomainParticipant shared_ptr must not be null");
    }
    start_graph("fastdds", participant_->get_domain_id());
    init_parameter_overrides();
    init_sim_time();
    start_parameter_infrastructure();
    register_active_node(this);
  }

  Node::~Node()
  {
    unregister_active_node(this);
    shutdown();
  }

  std::shared_ptr<Node> Node::make_shared(int domain_id)
  {
    return std::make_shared<Node>(domain_id);
  }
  std::shared_ptr<Node> Node::make_shared(int domain_id, const std::string &name)
  {
    return std::make_shared<Node>(domain_id, name);
  }
  std::shared_ptr<Node> Node::make_shared(int domain_id, const std::string &name, const std::string &ns)
  {
    return std::make_shared<Node>(domain_id, name, ns);
  }
  std::shared_ptr<Node> Node::make_shared(int domain_id, const std::string &name, const std::string &ns, const NodeOptions &options)
  {
    return std::make_shared<Node>(domain_id, name, ns, options);
  }
  std::shared_ptr<Node> Node::make_shared(const std::string &name)
  {
    return std::make_shared<Node>(name);
  }
  std::shared_ptr<Node> Node::make_shared(const std::string &name, const std::string &ns)
  {
    return std::make_shared<Node>(name, ns);
  }
  std::shared_ptr<Node> Node::make_shared(const std::string &name, const std::string &ns, const NodeOptions &options)
  {
    return std::make_shared<Node>(name, ns, options);
  }
  std::shared_ptr<Node> Node::make_shared(std::shared_ptr<eprosima::fastdds::dds::DomainParticipant> participant)
  {
    return std::make_shared<Node>(std::move(participant));
  }
  std::shared_ptr<Node> Node::make_shared(
      std::shared_ptr<eprosima::fastdds::dds::DomainParticipant> participant, const std::string &name)
  {
    return std::make_shared<Node>(std::move(participant), name);
  }
  std::shared_ptr<Node> Node::make_shared(
      std::shared_ptr<eprosima::fastdds::dds::DomainParticipant> participant,
      const std::string &name, const std::string &ns)
  {
    return std::make_shared<Node>(std::move(participant), name, ns);
  }

  std::shared_ptr<eprosima::fastdds::dds::DomainParticipant> Node::get_participant() const
  {
    return participant_;
  }
  const char *Node::get_name() const { return name_.c_str(); }
  const char *Node::get_namespace() const { return namespace_.c_str(); }

  static std::string compute_fully_qualified_name(const std::string &namespace_, const std::string &name_)
  {
    if (namespace_.empty() || namespace_ == "/")
    {
      return "/" + name_;
    }
    std::string ns = namespace_;
    if (ns.front() != '/') ns = "/" + ns;
    if (ns.back() == '/') return ns + name_;
    return ns + "/" + name_;
  }

  const char *Node::get_fully_qualified_name() const
  {
    std::call_once(fully_qualified_name_once_,
                   [this] { fully_qualified_name_ = compute_fully_qualified_name(namespace_, name_); });
    return fully_qualified_name_.c_str();
  }

  const Node::NodeOptions &Node::get_node_options() const { return node_options_; }
  Logger Node::get_logger() const { return Logger(detail::node_logger_name(namespace_, name_)); }
  Clock::SharedPtr Node::get_clock() const { return clock_; }

  void Node::notify_spin_wakeup()
  {
    std::lock_guard<std::mutex> lock(stop_guard_mutex_);
    if (stop_guard_ != nullptr)
    {
      try { stop_guard_->set_trigger_value(true); }
      catch (...) {}
    }
  }

  void Node::spin()
  {
    if (detail::DdsCallbackScope::holds(callback_mutex_.get()))
      throw std::runtime_error("Cannot spin a node from its own callback");
    eprosima::fastdds::dds::GuardCondition wakeup_cond;
    eprosima::fastdds::dds::WaitSet unified_ws;
    {
      std::lock_guard<std::mutex> lock(stop_guard_mutex_);
      if (stop_guard_) throw std::runtime_error("Node is already spinning");
      unified_ws.attach_condition(wakeup_cond);
      stop_flag_.store(false, std::memory_order_release);
      stop_guard_ = &wakeup_cond;
    }

    std::unordered_set<ISubscription *> attached_set;
    std::vector<std::shared_ptr<ISubscription>> attached_subs;

    auto cleanup = [&]() {
      {
        std::lock_guard<std::mutex> lock(stop_guard_mutex_);
        stop_guard_ = nullptr;
      }
      for (auto &sub : attached_subs)
      {
        if (sub) sub->detach_from_waitset(unified_ws);
      }
      (void)unified_ws.detach_condition(wakeup_cond);
    };

    auto sync_subscriptions = [&]() {
      const auto first_new = attached_subs.size();
      {
        std::lock_guard<std::mutex> lock(entity_list_mutex_);
        for (auto &sub : subscription_list_)
        {
          if (sub && attached_set.insert(sub.get()).second)
          {
            attached_subs.push_back(sub);
          }
        }
      }
      // Joining a receive thread can wait for a callback that creates another entity.
      for (auto i = first_new; i < attached_subs.size(); ++i)
      {
        attached_subs[i]->add_to_waitset(unified_ws);
      }
    };

    try
    {
      std::vector<std::shared_ptr<ITimerBase>> timers;
      uint64_t synced_gen = ~uint64_t{0};
      eprosima::fastdds::dds::ConditionSeq active;
      while (!closed_.load(std::memory_order_acquire) &&
             !global_stop_flag.load(std::memory_order_acquire) &&
             !stop_flag_.load(std::memory_order_acquire))
      {
        // Reset the wakeup first so an entity added after the generation check still wakes the wait below.
        wakeup_cond.set_trigger_value(false);
        if (closed_.load() || global_stop_flag.load() || stop_flag_.load()) break;
        const uint64_t gen = entity_generation_.load(std::memory_order_acquire);
        if (gen != synced_gen)
        {
          synced_gen = gen;
          sync_subscriptions();
          timers.clear();
          std::lock_guard<std::mutex> lock(timer_list_mutex_);
          for (auto &timer : timer_list_) timers.push_back(timer);
        }

        try
        {
          active.clear();
          dds::Duration_t timeout = to_fastdds_duration(timer_wait_timeout(timers));
          dds::ReturnCode_t ret = unified_ws.wait(active, timeout);
          if (closed_.load(std::memory_order_acquire) ||
              global_stop_flag.load(std::memory_order_acquire) ||
              stop_flag_.load(std::memory_order_acquire))
          {
            break;
          }
          if (ret == dds::RETCODE_OK)
          {
            for (auto &sub : attached_subs)
            {
              if (!sub) continue;
              if (sub->is_stopped())
              {
                // An unread sample would otherwise keep waking this wait set.
                sub->detach_from_waitset(unified_ws);
                sub.reset();
                continue;
              }
              (void)sub->invoke_if_data();
            }
          }
        }
        catch (const std::exception &e)
        {
          std::cerr << "Exception in Node::spin: " << e.what() << std::endl;
        }
        catch (...)
        {
          std::cerr << "Unknown exception in Node::spin." << std::endl;
        }

        for (auto &timer : timers)
        {
          try
          {
            (void)timer->execute_if_ready();
          }
          catch (const std::exception &e)
          {
            std::cerr << "Exception in timer execution: " << e.what() << std::endl;
          }
          catch (...)
          {
            std::cerr << "Unknown exception in timer execution." << std::endl;
          }
        }
      }
    }
    catch (...)
    {
      cleanup();
      throw;
    }

    cleanup();
    if (global_stop_flag.load(std::memory_order_acquire))
    {
      shutdown();
    }
  }

  void Node::stop_spin()
  {
    stop_flag_.store(true, std::memory_order_release);
    notify_spin_wakeup();
  }

  bool Node::try_spin_some()
  {
    const bool received = core::dispatch_entities(entity_list_mutex_, subscription_list_,
        [](ISubscription &sub) { return sub.invoke_if_data(); });
    // Subscription callbacks may have registered new timers.
    const bool fired = core::dispatch_entities(timer_list_mutex_, timer_list_,
        [](ITimerBase &timer) { return timer.execute_if_ready(); });
    return received || fired;
  }

  void Node::spin_some()
  {
    try_spin_some();
  }

  // -------------------------------------------------------------------------
  // Simulation time (use_sim_time)
  // -------------------------------------------------------------------------

  void Node::wake_for_clock_update()
  {
    notify_spin_wakeup();
  }

  void Node::shutdown()
  {
    if (closed_.exchange(true, std::memory_order_acq_rel)) return;
    stop_graph();
    stop_parameter_infrastructure();
    clock_->set_ros_time_update_callback(nullptr);
    {
      std::shared_ptr<void> sim_time_source;
      {
        std::lock_guard<std::mutex> lock(sim_time_mutex_);
        sim_time_source = std::move(sim_time_source_);
      }
    }
    stop_spin();

    std::forward_list<std::shared_ptr<IPublisher>> pubs;
    core::EntityList<ISubscription> subs;
    std::forward_list<std::shared_ptr<IService>> srvs;
    std::forward_list<std::shared_ptr<IClient>> clis;
    {
      std::lock_guard<std::mutex> lock(entity_list_mutex_);
      pubs.swap(publisher_list_);
      subs.swap(subscription_list_);
      srvs.swap(service_list_);
      clis.swap(client_list_);
    }

    for (auto &s : srvs) { if (s) s->stop(); }
    for (auto &c : clis) { if (c) c->stop(); }
    for (auto &sub : subs) { if (sub) sub->stop(); }
    srvs.clear();
    clis.clear();
    subs.clear();
    pubs.clear();

    {
      std::lock_guard<std::mutex> lock(timer_list_mutex_);
      for (auto &timer : timer_list_)
      {
        if (timer) timer->stop();
      }
      timer_list_.clear();
    }
  }

  // -------------------------------------------------------------------------
  // Parameter methods
  // -------------------------------------------------------------------------
#include "local_parameters.inc"
#include "parameter_runtime.inc"

  void init(int argc, char *argv[])
  {
    global_stop_flag.store(false, std::memory_order_release);

    struct sigaction sa{};
    sa.sa_handler = lwrcl_signal_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    if (::sigaction(SIGINT, &sa, nullptr) != 0 || ::sigaction(SIGTERM, &sa, nullptr) != 0)
    {
      throw std::runtime_error("Failed to set signal handler.");
    }

    std::string params_file_path = get_params_file_path(argc, argv);
    if (!params_file_path.empty())
    {
      std::cout << "Loading parameters from file: " << params_file_path << std::endl;
      load_parameters(params_file_path);
    }
    load_parameter_arguments(argc, argv);
    load_log_level_arguments(argc, argv);
  }

  bool ok() { return !global_stop_flag.load(std::memory_order_acquire); }

  void spin(std::shared_ptr<Node> node)
  {
    if (node == nullptr)
    {
      throw std::runtime_error("Node pointer is invalid!");
    }
    if (!node->closed_.load(std::memory_order_acquire))
    {
      node->spin();
    }
  }

  void stop_spin()
  {
    global_stop_flag.store(true, std::memory_order_release);
    wake_all_active_nodes();
  }

  void spin_some(std::shared_ptr<Node> node)
  {
    if (node == nullptr)
    {
      throw std::runtime_error("Node pointer is invalid!");
    }
    if (!node->closed_.load(std::memory_order_acquire))
    {
      node->spin_some();
    }
  }

  void shutdown()
  {
    global_stop_flag.store(true, std::memory_order_release);
    wake_all_active_nodes();
  }

  void sleep_for(const lwrcl::Duration &duration)
  {
    if (duration.nanoseconds() > 0)
    {
      std::this_thread::sleep_for(std::chrono::nanoseconds(duration.nanoseconds()));
    }
  }
} // namespace lwrcl
