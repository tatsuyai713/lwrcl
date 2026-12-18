#include "core/executor.hpp"
#include "lwrcl.hpp"
#include "../../../common/src/sim_time_support.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <map>
#if defined(__unix__) || defined(__APPLE__)
#include <sys/resource.h>
#endif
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
    std::mutex &active_nodes_mutex()
    {
      static std::mutex mtx;
      return mtx;
    }

    std::unordered_set<Node *> &active_nodes()
    {
      static std::unordered_set<Node *> nodes;
      return nodes;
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
        if (n != nullptr) n->stop_spin();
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

#if defined(Z_FEATURE_SHARED_MEMORY) && defined(Z_FEATURE_UNSTABLE_API)
    // Zenoh locks its shared-memory pool (16 MiB by default) and every mapped
    // peer segment with mlock(). Docker and most Linux systems allow 8 MiB per
    // process, Android apps far less; the pool then fails with ENOMEM and every
    // message silently goes over the heap. Raise the soft limit when allowed,
    // otherwise shrink the pool to half the limit, keeping room for the
    // segments of other processes that this one maps.
    void fit_shm_pool_to_memlock(zenoh::Config &cfg)
    {
#if defined(RLIMIT_MEMLOCK)
      constexpr rlim_t wanted = 32u * 1024u * 1024u;  // the 16 MiB pool and peer segments
      struct rlimit limit{};
      if (getrlimit(RLIMIT_MEMLOCK, &limit) != 0 || limit.rlim_cur == RLIM_INFINITY ||
          limit.rlim_cur >= wanted)
        return;
      if (limit.rlim_max == RLIM_INFINITY || limit.rlim_max > limit.rlim_cur)
      {
        struct rlimit raised = limit;
        raised.rlim_cur = (limit.rlim_max == RLIM_INFINITY || limit.rlim_max > wanted) ? wanted : limit.rlim_max;
        if (setrlimit(RLIMIT_MEMLOCK, &raised) == 0) limit = raised;
        if (limit.rlim_cur >= wanted) return;
      }
      const size_t pool = static_cast<size_t>(limit.rlim_cur / 2) & ~static_cast<size_t>(4095);
      if (pool < 64u * 1024u)
      {
        std::cerr << "[lwrcl/zenoh] RLIMIT_MEMLOCK is " << limit.rlim_cur
                  << " bytes: shared memory stays off (raise it with `ulimit -l` or docker --ulimit memlock=-1)"
                  << std::endl;
        return;
      }
      try
      {
        cfg.insert_json5("transport/shared_memory/transport_optimization/pool_size", std::to_string(pool));
      }
      catch (const std::exception &e)
      {
        std::cerr << "Warning: failed to set the zenoh shared-memory pool size: " << e.what() << std::endl;
      }
#else
      (void)cfg;
#endif
    }
#endif

    zenoh::Config make_zenoh_config()
    {
      const char *cfg_uri = std::getenv("ZENOH_SESSION_CONFIG_URI");
      const bool from_file = cfg_uri && cfg_uri[0] != '\0';
      zenoh::Config cfg = from_file ? zenoh::Config::from_file(cfg_uri) : zenoh::Config::create_default();
      if (!from_file)
      {
        // Same default as rmw_zenoh_cpp: samples carry HLC timestamps, which the
        // AdvancedPublisher cache used for TRANSIENT_LOCAL requires.
        try
        {
          cfg.insert_json5("timestamping/enabled", "true");
        }
        catch (const std::exception &e)
        {
          std::cerr << "Warning: failed to enable zenoh timestamping: " << e.what() << std::endl;
        }
#if defined(Z_FEATURE_SHARED_MEMORY) && defined(Z_FEATURE_UNSTABLE_API)
        // Fixed-size messages are written into the session's shared-memory
        // pool (Publisher::borrow_loaned_message), which needs both settings.
        for (const char *key : {"transport/shared_memory/enabled",
                                "transport/shared_memory/transport_optimization/enabled"})
        {
          try
          {
            cfg.insert_json5(key, "true");
          }
          catch (const std::exception &e)
          {
            std::cerr << "Warning: failed to enable zenoh shared memory (" << key << "): " << e.what() << std::endl;
          }
        }
        fit_shm_pool_to_memlock(cfg);
#endif
      }

      const char *router = std::getenv("ZENOH_ROUTER");
      if (router && router[0] != '\0')
      {
        try
        {
          std::string json_arr = "[\"" + std::string(router) + "\"]";
          cfg.insert_json5("connect/endpoints", json_arr);
        }
        catch (const std::exception &e)
        {
          std::cerr << "Warning: failed to set ZENOH_ROUTER: " << e.what() << std::endl;
        }
      }

      const char *override_env = std::getenv("ZENOH_CONFIG_OVERRIDE");
      if (override_env && override_env[0] != '\0')
      {
        std::string s(override_env);
        size_t start = 0;
        while (start < s.size())
        {
          size_t sep = s.find(';', start);
          std::string item = (sep == std::string::npos) ? s.substr(start) : s.substr(start, sep - start);
          size_t eq = item.find('=');
          if (eq != std::string::npos)
          {
            std::string k = item.substr(0, eq);
            std::string v = item.substr(eq + 1);
            try
            {
              cfg.insert_json5(k, v);
            }
            catch (const std::exception &e)
            {
              std::cerr << "Warning: ignoring ZENOH_CONFIG_OVERRIDE entry '" << item << "': " << e.what() << std::endl;
            }
          }
          if (sep == std::string::npos) break;
          start = sep + 1;
        }
      }

      return cfg;
    }
  } // namespace

  std::shared_ptr<ZenohParticipant> ZenohParticipant::get_default(size_t domain_id)
  {
    static std::mutex mtx;
    static std::weak_ptr<ZenohSession> shared_session;
    static std::map<size_t, std::weak_ptr<ZenohParticipant>> participants;

    std::lock_guard<std::mutex> lock(mtx);
    if (auto existing = participants[domain_id].lock())
    {
      return existing;
    }
    auto session = shared_session.lock();
    if (!session)
    {
      session = std::make_shared<ZenohSession>(zenoh::Session::open(make_zenoh_config()));
      shared_session = session;
    }
    auto participant = std::make_shared<ZenohParticipant>(domain_id, std::move(session));
    participants[domain_id] = participant;
    return participant;
  }

#include "../../../common/src/executors.inc"

  Node::SharedPtr Node::make_shared(int domain_id)
  {
    return std::make_shared<Node>(domain_id);
  }
  Node::SharedPtr Node::make_shared(int domain_id, const std::string &name)
  {
    return std::make_shared<Node>(domain_id, name);
  }
  Node::SharedPtr Node::make_shared(int domain_id, const std::string &name, const std::string &ns)
  {
    return std::make_shared<Node>(domain_id, name, ns);
  }
  Node::SharedPtr Node::make_shared(int domain_id, const std::string &name, const std::string &ns, const NodeOptions &options)
  {
    return std::make_shared<Node>(domain_id, name, ns, options);
  }
  Node::SharedPtr Node::make_shared(const std::string &name)
  {
    return std::make_shared<Node>(name);
  }
  Node::SharedPtr Node::make_shared(const std::string &name, const std::string &ns)
  {
    return std::make_shared<Node>(name, ns);
  }
  Node::SharedPtr Node::make_shared(const std::string &name, const std::string &ns, const NodeOptions &options)
  {
    return std::make_shared<Node>(name, ns, options);
  }
  Node::SharedPtr Node::make_shared(std::shared_ptr<ZenohParticipant> participant)
  {
    return std::make_shared<Node>(std::move(participant));
  }
  Node::SharedPtr Node::make_shared(std::shared_ptr<ZenohParticipant> participant, const std::string &name)
  {
    return std::make_shared<Node>(std::move(participant), name);
  }
  Node::SharedPtr Node::make_shared(std::shared_ptr<ZenohParticipant> participant, const std::string &name, const std::string &ns)
  {
    return std::make_shared<Node>(std::move(participant), name, ns);
  }

  Node::Node(int domain_id) : Node(domain_id, "lwrcl_node", "/", NodeOptions()) {}
  Node::Node(int domain_id, const std::string &name) : Node(domain_id, name, "/", NodeOptions()) {}
  Node::Node(int domain_id, const std::string &name, const std::string &ns)
      : Node(domain_id, name, ns, NodeOptions()) {}

  Node::Node(int domain_id, const std::string &name, const std::string &ns, const NodeOptions &options)
      : callback_mutex_(std::make_shared<std::mutex>()),
        node_cv_(std::make_shared<std::condition_variable>()),
        node_cv_mutex_(std::make_shared<std::mutex>()),
        node_data_pending_(std::make_shared<std::atomic<bool>>(false)),
        clock_(std::make_shared<Clock>(Clock::ClockType::ROS_TIME)),
        name_(name.empty() ? "lwrcl_node" : name),
        namespace_(ns.empty() ? "/" : (ns.front() == '/' ? ns : "/" + ns)),
        node_options_(options),
        participant_owned_(true)
  {
    size_t dom = domain_id >= 0 ? static_cast<size_t>(domain_id) : zenoh_compat::get_domain_id();
    init_zenoh_session(dom);
    register_active_node(this);
    init_sim_time();
  }

  Node::Node(const std::string &name)
      : Node(static_cast<int>(zenoh_compat::get_domain_id()), name, "/", NodeOptions()) {}
  Node::Node(const std::string &name, const std::string &ns)
      : Node(static_cast<int>(zenoh_compat::get_domain_id()), name, ns, NodeOptions()) {}
  Node::Node(const std::string &name, const std::string &ns, const NodeOptions &options)
      : Node(static_cast<int>(zenoh_compat::get_domain_id()), name, ns, options) {}

  Node::Node(std::shared_ptr<ZenohParticipant> participant)
      : Node(std::move(participant), "lwrcl_node", "/") {}
  Node::Node(std::shared_ptr<ZenohParticipant> participant, const std::string &name)
      : Node(std::move(participant), name, "/") {}

  Node::Node(std::shared_ptr<ZenohParticipant> participant, const std::string &name, const std::string &ns)
      : participant_(std::move(participant)),
        callback_mutex_(std::make_shared<std::mutex>()),
        node_cv_(std::make_shared<std::condition_variable>()),
        node_cv_mutex_(std::make_shared<std::mutex>()),
        node_data_pending_(std::make_shared<std::atomic<bool>>(false)),
        clock_(std::make_shared<Clock>(Clock::ClockType::ROS_TIME)),
        name_(name.empty() ? "lwrcl_node" : name),
        namespace_(ns.empty() ? "/" : (ns.front() == '/' ? ns : "/" + ns)),
        node_options_(NodeOptions()),
        participant_owned_(false)
  {
    if (!participant_)
    {
      throw std::invalid_argument("ZenohParticipant pointer must not be null");
    }
    node_id_ = participant_->next_entity_id();
    try
    {
      const std::string lv_key = zenoh_compat::make_liveliness_keyexpr(
          participant_->domain_id(),
          participant_->zid_str(),
          node_id_,
          node_id_,
          "NN",
          namespace_,
          name_);
      node_lv_token_.emplace(participant_->session().liveliness_declare_token(
          zenoh::KeyExpr(lv_key)));
    }
    catch (...)
    {
    }
    register_active_node(this);
    init_sim_time();
  }

  Node::~Node()
  {
    unregister_active_node(this);
    shutdown();
  }

  void Node::init_zenoh_session(size_t domain_id)
  {
    participant_ = ZenohParticipant::get_default(domain_id);
    node_id_ = participant_->next_entity_id();
    try
    {
      const std::string lv_key = zenoh_compat::make_liveliness_keyexpr(
          participant_->domain_id(),
          participant_->zid_str(),
          node_id_,
          node_id_,
          "NN",
          namespace_,
          name_);
      node_lv_token_.emplace(participant_->session().liveliness_declare_token(
          zenoh::KeyExpr(lv_key)));
    }
    catch (...)
    {
    }
  }

  void Node::notify_spin_wakeup()
  {
    if (node_cv_ && node_cv_mutex_)
    {
      {
        std::lock_guard<std::mutex> lock(*node_cv_mutex_);
      }
      node_cv_->notify_all();
    }
  }

  std::shared_ptr<ZenohParticipant> Node::get_participant() const
  {
    return participant_;
  }

#include "../../../common/src/node_accessors.inc"
  void Node::apply_use_sim_time(bool enable)
  {
    std::shared_ptr<void> released;
    {
      std::lock_guard<std::mutex> lock(sim_time_mutex_);
      if (enable == static_cast<bool>(sim_time_source_))
      {
        return;
      }
      if (enable)
      {
        if (closed_.load(std::memory_order_acquire))
        {
          return;
        }
        try
        {
          sim_time_source_ = std::make_shared<detail::SimTimeSource<Node>>(
              get_participant(), name_, get_namespace(), clock_);
        }
        catch (const std::exception &e)
        {
          // Keep running on system time rather than failing the node.
          get_logger().log(WARN, "use_sim_time: cannot subscribe to /clock (%s); using system time", e.what());
        }
      }
      else
      {
        released = std::move(sim_time_source_);
      }
    }
    // The time source joins its thread on destruction: do it unlocked.
    released.reset();
  }

  void Node::on_parameter_set(const Parameter &param)
  {
    if (param.get_name() != "use_sim_time" || detail::is_sim_clock_node_name(name_))
    {
      return;
    }
    bool enable = false;
    if (detail::use_sim_time_from_parameter(param, enable))
    {
      apply_use_sim_time(enable);
    }
  }

  void Node::wake_for_clock_update()
  {
    // The spin wait only returns on pending data, so flag it.
    if (node_cv_ && node_cv_mutex_ && node_data_pending_)
    {
      {
        std::lock_guard<std::mutex> lock(*node_cv_mutex_);
        node_data_pending_->store(true, std::memory_order_release);
      }
      node_cv_->notify_all();
    }
  }

  void Node::shutdown()
  {
    if (closed_.exchange(true, std::memory_order_acq_rel)) return;
    clock_->set_ros_time_update_callback(nullptr);
    {
      std::shared_ptr<void> sim_time_source;
      {
        std::lock_guard<std::mutex> lock(sim_time_mutex_);
        sim_time_source = std::move(sim_time_source_);
      }
    }
    stop_spin();

    {
      std::lock_guard<std::mutex> lock(entity_list_mutex_);
      for (auto &sub : subscription_list_)
      {
        if (sub) { sub->detach_from_node(); sub->stop(); }
      }
      for (auto &srv : service_list_)
      {
        if (srv) srv->stop();
      }
      for (auto &cli : client_list_)
      {
        if (cli) cli->stop();
      }
      subscription_list_.clear();
      publisher_list_.clear();
      service_list_.clear();
      client_list_.clear();
    }
    {
      std::lock_guard<std::mutex> lock(timer_list_mutex_);
      for (auto &t : timer_list_)
      {
        if (t) t->stop();
      }
      timer_list_.clear();
    }
    node_lv_token_.reset();
    if (participant_owned_)
    {
      participant_.reset();
    }
  }

  bool Node::try_spin_some()
  {
    if (closed_.load(std::memory_order_acquire)) return false;
    bool did_work = false;
    std::vector<std::shared_ptr<ISubscription>> subs;
    {
      std::lock_guard<std::mutex> lock(entity_list_mutex_);
      for (auto &s : subscription_list_)
      {
        if (s) subs.push_back(s);
      }
    }
    for (auto &s : subs)
    {
      if (s->invoke_pending()) did_work = true;
    }
    std::vector<std::shared_ptr<ITimerBase>> timers;
    {
      std::lock_guard<std::mutex> lock(timer_list_mutex_);
      for (auto &t : timer_list_)
      {
        if (t) timers.push_back(t);
      }
    }
    for (auto &t : timers)
    {
      if (t->execute_if_ready()) did_work = true;
    }
    return did_work;
  }

  void Node::spin_some()
  {
    (void)try_spin_some();
  }

  void Node::spin()
  {
    stop_flag_.store(false, std::memory_order_release);
    std::vector<std::shared_ptr<ISubscription>> subs;
    std::vector<std::shared_ptr<ITimerBase>> timers;
    uint64_t synced_gen = ~uint64_t{0};

    while (!closed_.load(std::memory_order_acquire) &&
           !global_stop_flag.load(std::memory_order_acquire) &&
           !stop_flag_.load(std::memory_order_acquire))
    {
      if (node_data_pending_)
      {
        node_data_pending_->store(false, std::memory_order_release);
      }
      const uint64_t gen = entity_generation_.load(std::memory_order_acquire);
      if (gen != synced_gen)
      {
        synced_gen = gen;
        subs.clear();
        {
          std::lock_guard<std::mutex> lock(entity_list_mutex_);
          for (auto &s : subscription_list_)
          {
            if (s) subs.push_back(s);
          }
        }
        timers.clear();
        {
          std::lock_guard<std::mutex> lock(timer_list_mutex_);
          for (auto &t : timer_list_)
          {
            if (t) timers.push_back(t);
          }
        }
      }
      for (auto &s : subs)
      {
        s->invoke_pending();
      }

      for (auto &t : timers)
      {
        try { (void)t->execute_if_ready(); }
        catch (const std::exception &e) { std::cerr << "Exception in timer execution: " << e.what() << std::endl; }
        catch (...) {}
      }

      if (closed_.load(std::memory_order_acquire) ||
          global_stop_flag.load(std::memory_order_acquire) ||
          stop_flag_.load(std::memory_order_acquire))
      {
        break;
      }

      const auto wait_dur = timer_wait_timeout(timers);
      if (wait_dur > std::chrono::nanoseconds::zero() && node_cv_ && node_cv_mutex_)
      {
        std::unique_lock<std::mutex> lock(*node_cv_mutex_);
        node_cv_->wait_for(lock, wait_dur, [this, synced_gen]() {
          return closed_.load(std::memory_order_acquire) ||
                 global_stop_flag.load(std::memory_order_acquire) ||
                 stop_flag_.load(std::memory_order_acquire) ||
                 entity_generation_.load(std::memory_order_acquire) != synced_gen ||
                 (node_data_pending_ && node_data_pending_->load(std::memory_order_acquire));
        });
      }
    }
  }

#include "../../../common/src/node_runtime.inc"
} // namespace lwrcl
