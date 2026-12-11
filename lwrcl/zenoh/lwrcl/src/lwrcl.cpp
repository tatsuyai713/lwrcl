#include "lwrcl.hpp"
#include "../../../common/src/sim_time_support.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <map>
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

  void lwrcl_signal_handler(int signal)
  {
    if (signal == SIGINT || signal == SIGTERM)
    {
      static const char message[] = "SIGINT/SIGTERM received, shutting down...\n";
      (void)::write(STDERR_FILENO, message, sizeof(message) - 1);
      global_stop_flag.store(true, std::memory_order_release);
      s_signal_status = signal;
    }
  }

  namespace executors
  {
    SingleThreadedExecutor::SingleThreadedExecutor() : stop_flag_(true) {}

    SingleThreadedExecutor::~SingleThreadedExecutor()
    {
      cancel();
      clear();
    }

    void SingleThreadedExecutor::add_node(Node::SharedPtr node)
    {
      if (node == nullptr) throw std::runtime_error("Error: Node pointer is null, cannot add to executor.");
      std::lock_guard<std::mutex> lock(mutex_);
      if (std::find(nodes_.begin(), nodes_.end(), node) == nodes_.end())
      {
        nodes_.emplace_back(std::move(node));
      }
    }

    void SingleThreadedExecutor::remove_node(Node::SharedPtr node)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (node != nullptr)
      {
        nodes_.erase(std::remove(nodes_.begin(), nodes_.end(), node), nodes_.end());
      }
    }

    void SingleThreadedExecutor::clear()
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (auto &node : nodes_)
      {
        if (node != nullptr && !node->closed_.load(std::memory_order_acquire))
        {
          node->stop_spin();
        }
      }
      nodes_.clear();
    }

    void SingleThreadedExecutor::cancel()
    {
      cancel_requested_.store(true, std::memory_order_release);
      stop_flag_.store(true, std::memory_order_release);
      std::vector<Node::SharedPtr> snapshot;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot = nodes_;
      }
      for (const auto &node : snapshot)
      {
        if (node != nullptr && !node->closed_.load(std::memory_order_acquire))
        {
          node->stop_spin();
        }
      }
    }

    void SingleThreadedExecutor::spin()
    {
      if (cancel_requested_.exchange(false, std::memory_order_acq_rel)) return;
      stop_flag_.store(false, std::memory_order_release);

      std::vector<Node::SharedPtr> snapshot;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot = nodes_;
      }
      if (snapshot.empty()) return;

      if (snapshot.size() == 1)
      {
        if (snapshot[0] && !snapshot[0]->closed_.load(std::memory_order_acquire))
        {
          lwrcl::spin(snapshot[0]);
        }
        return;
      }

      while (!stop_flag_.load(std::memory_order_acquire) &&
             !global_stop_flag.load(std::memory_order_acquire))
      {
        bool any_work = false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          snapshot = nodes_;
        }
        for (const auto &node : snapshot)
        {
          if (node != nullptr && !node->closed_.load(std::memory_order_acquire))
          {
            if (node->try_spin_some()) any_work = true;
          }
        }
        if (!any_work)
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      }
    }

    void SingleThreadedExecutor::spin_some()
    {
      std::vector<Node::SharedPtr> snapshot;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot = nodes_;
      }
      for (const auto &node : snapshot)
      {
        if (node != nullptr && !node->closed_.load(std::memory_order_acquire))
        {
          lwrcl::spin_some(node);
        }
      }
    }

    MultiThreadedExecutor::MultiThreadedExecutor(size_t number_of_threads)
        : stop_flag_(true), configured_threads_(number_of_threads)
    {
    }

    MultiThreadedExecutor::~MultiThreadedExecutor()
    {
      cancel();
      std::vector<std::thread> to_join;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        to_join.swap(threads_);
      }
      for (auto &t : to_join)
      {
        if (t.joinable())
        {
          if (t.get_id() == std::this_thread::get_id()) t.detach();
          else t.join();
        }
      }
      clear();
    }

    void MultiThreadedExecutor::add_node(Node::SharedPtr node)
    {
      if (node == nullptr) throw std::runtime_error("Error: Node pointer is null, cannot add to executor.");
      std::lock_guard<std::mutex> lock(mutex_);
      if (std::find(nodes_.begin(), nodes_.end(), node) == nodes_.end())
      {
        nodes_.emplace_back(std::move(node));
      }
    }

    void MultiThreadedExecutor::remove_node(Node::SharedPtr node)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (node != nullptr)
      {
        nodes_.erase(std::remove(nodes_.begin(), nodes_.end(), node), nodes_.end());
      }
    }

    void MultiThreadedExecutor::cancel()
    {
      cancel_requested_.store(true, std::memory_order_release);
      stop_flag_.store(true, std::memory_order_release);
      std::vector<Node::SharedPtr> snapshot;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot = nodes_;
      }
      for (const auto &node : snapshot)
      {
        if (node != nullptr && !node->closed_.load(std::memory_order_acquire))
        {
          node->stop_spin();
        }
      }
    }

    void MultiThreadedExecutor::clear()
    {
      cancel();
      std::vector<std::thread> to_join;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        to_join.swap(threads_);
        nodes_.clear();
      }
      for (auto &t : to_join)
      {
        if (t.joinable())
        {
          if (t.get_id() == std::this_thread::get_id()) t.detach();
          else t.join();
        }
      }
    }

    void MultiThreadedExecutor::spin()
    {
      if (cancel_requested_.exchange(false, std::memory_order_acq_rel)) return;

      std::vector<Node::SharedPtr> nodes_snapshot;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_flag_.store(false, std::memory_order_release);
        nodes_snapshot = nodes_;
      }
      if (nodes_snapshot.empty()) return;

      active_threads_.store(nodes_snapshot.size(), std::memory_order_release);
      {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto &node : nodes_snapshot)
        {
          threads_.emplace_back([this, node]() {
            if (node != nullptr && !node->closed_.load(std::memory_order_acquire) &&
                !stop_flag_.load(std::memory_order_acquire))
            {
              lwrcl::spin(node);
            }
          });
        }
      }

      std::vector<std::thread> local_threads;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        local_threads.swap(threads_);
      }
      for (auto &t : local_threads)
      {
        if (t.joinable()) t.join();
      }
      active_threads_.store(0, std::memory_order_release);
    }

    void MultiThreadedExecutor::spin_some()
    {
      std::vector<Node::SharedPtr> nodes_snapshot;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        nodes_snapshot = nodes_;
      }
      for (const auto &node : nodes_snapshot)
      {
        if (node != nullptr && !node->closed_.load(std::memory_order_acquire))
        {
          lwrcl::spin_some(node);
        }
      }
    }

    int MultiThreadedExecutor::get_number_of_threads() const
    {
      size_t active = active_threads_.load(std::memory_order_acquire);
      if (active > 0) return static_cast<int>(active);
      if (configured_threads_ > 0) return static_cast<int>(configured_threads_);
      return static_cast<int>(nodes_.size());
    }
  } // namespace executors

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

  const std::string &Node::get_name() const
  {
    return name_;
  }

  const std::string &Node::get_namespace() const
  {
    return namespace_;
  }

  std::string Node::get_fully_qualified_name() const
  {
    if (namespace_ == "/") return "/" + name_;
    if (namespace_.back() == '/') return namespace_ + name_;
    return namespace_ + "/" + name_;
  }

  Logger Node::get_logger() const
  {
    return Logger(name_);
  }

  const Node::NodeOptions &Node::get_node_options() const
  {
    return node_options_;
  }

  Clock::SharedPtr Node::get_clock() const
  {
    return clock_;
  }

  void Node::stop_spin()
  {
    stop_flag_.store(true, std::memory_order_release);
    notify_spin_wakeup();
  }

  // -------------------------------------------------------------------------
  // Simulation time (use_sim_time)
  // -------------------------------------------------------------------------
  void Node::init_sim_time()
  {
    // Re-evaluate ROS-time timers whenever simulation time moves.
    clock_->set_ros_time_update_callback([this]() { wake_for_clock_update(); });
    if (detail::is_sim_clock_node_name(name_))
    {
      return;
    }
    bool use_sim_time = false;
    Parameter override_param;
    if (find_parameter_override(
            node_options_.parameter_overrides(), get_fully_qualified_name(), name_, "use_sim_time", override_param))
    {
      (void)detail::use_sim_time_from_parameter(override_param, use_sim_time);
    }
    {
      std::lock_guard<std::mutex> lock(parameters_mutex_);
      parameters_["use_sim_time"] = Parameter("use_sim_time", use_sim_time);
    }
    if (use_sim_time)
    {
      apply_use_sim_time(true);
    }
  }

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

  Parameter Node::declare_parameter_impl(const std::string &name, const Parameter &default_param)
  {
    Parameter chosen = default_param;
    Parameter override_param;
    if (find_parameter_override(
            node_options_.parameter_overrides(), get_fully_qualified_name(), name_, name, override_param))
    {
      chosen = override_param;
    }
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it != parameters_.end()) return it->second;
    parameters_[name] = chosen;
    return chosen;
  }

  void Node::set_parameters(const std::vector<std::shared_ptr<ParameterBase>> &parameters)
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    for (const auto &p : parameters)
    {
      if (p)
      {
        if (auto typed = std::dynamic_pointer_cast<Parameter>(p))
        {
          parameters_[typed->get_name()] = *typed;
        }
      }
    }
    for (const auto &param : parameters)
    {
      if (auto typed = std::dynamic_pointer_cast<Parameter>(param)) on_parameter_set(*typed);
    }
  }

  void Node::set_parameters(const std::vector<Parameter> &parameters)
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    for (const auto &p : parameters)
    {
      parameters_[p.get_name()] = p;
    }
    for (const auto &param : parameters) on_parameter_set(param);
  }

  bool Node::declare_parameter(const std::string &name, const bool &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_bool();
  }
  int Node::declare_parameter(const std::string &name, const int &default_value)
  {
    return static_cast<int>(declare_parameter_impl(name, Parameter(name, static_cast<int64_t>(default_value))).as_int());
  }
  int64_t Node::declare_parameter(const std::string &name, const int64_t &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_int();
  }
  double Node::declare_parameter(const std::string &name, const double &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_double();
  }
  std::string Node::declare_parameter(const std::string &name, const std::string &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_string();
  }
  std::string Node::declare_parameter(const std::string &name, const char *default_value)
  {
    return declare_parameter(name, std::string(default_value ? default_value : ""));
  }
  std::vector<bool> Node::declare_parameter(const std::string &name, const std::vector<bool> &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_bool_array();
  }
  std::vector<int> Node::declare_parameter(const std::string &name, const std::vector<int> &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_integer_array();
  }
  std::vector<int64_t> Node::declare_parameter(const std::string &name, const std::vector<int64_t> &default_value)
  {
    std::vector<int> tmp(default_value.begin(), default_value.end());
    auto res = declare_parameter_impl(name, Parameter(name, tmp)).as_integer_array();
    return std::vector<int64_t>(res.begin(), res.end());
  }
  std::vector<double> Node::declare_parameter(const std::string &name, const std::vector<double> &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_double_array();
  }
  std::vector<std::string> Node::declare_parameter(const std::string &name, const std::vector<std::string> &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_string_array();
  }
  std::vector<uint8_t> Node::declare_parameter(const std::string &name, const std::vector<uint8_t> &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_byte_array();
  }

  Parameter Node::get_parameter(const std::string &name) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end())
    {
      throw std::runtime_error("Parameter not declared: " + name);
    }
    return it->second;
  }

  bool Node::get_parameter(const std::string &name, bool &bool_data) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    bool_data = it->second.as_bool();
    return true;
  }
  bool Node::get_parameter(const std::string &name, int &int_data) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    int_data = static_cast<int>(it->second.as_int());
    return true;
  }
  bool Node::get_parameter(const std::string &name, int64_t &int_data) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    int_data = it->second.as_int();
    return true;
  }
  bool Node::get_parameter(const std::string &name, double &double_data) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    double_data = it->second.as_double();
    return true;
  }
  bool Node::get_parameter(const std::string &name, std::string &string_data) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    string_data = it->second.as_string();
    return true;
  }
  bool Node::get_parameter(const std::string &name, std::vector<bool> &out) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    out = it->second.as_bool_array();
    return true;
  }
  bool Node::get_parameter(const std::string &name, std::vector<int> &out) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    out = it->second.as_integer_array();
    return true;
  }
  bool Node::get_parameter(const std::string &name, std::vector<int64_t> &out) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    const auto &arr = it->second.as_integer_array();
    out.assign(arr.begin(), arr.end());
    return true;
  }
  bool Node::get_parameter(const std::string &name, std::vector<double> &out) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    out = it->second.as_double_array();
    return true;
  }
  bool Node::get_parameter(const std::string &name, std::vector<std::string> &out) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    out = it->second.as_string_array();
    return true;
  }
  bool Node::get_parameter(const std::string &name, std::vector<uint8_t> &out) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    out = it->second.as_byte_array();
    return true;
  }

  void init(int argc, char *argv[])
  {
    global_stop_flag.store(false, std::memory_order_release);
    s_signal_status = 0;
    std::signal(SIGINT, lwrcl_signal_handler);
    std::signal(SIGTERM, lwrcl_signal_handler);
    const std::string params_file_path = get_params_file_path(argc, argv);
    if (!params_file_path.empty())
    {
      load_parameters(params_file_path);
    }
    load_parameter_arguments(argc, argv);
  }

  bool ok(void)
  {
    return !global_stop_flag.load(std::memory_order_acquire);
  }

  void shutdown(void)
  {
    global_stop_flag.store(true, std::memory_order_release);
    wake_all_active_nodes();
  }

  void stop_spin(void)
  {
    global_stop_flag.store(true, std::memory_order_release);
    wake_all_active_nodes();
  }

  void sleep_for(const lwrcl::Duration &duration)
  {
    int64_t ns = duration.nanoseconds();
    if (ns > 0) std::this_thread::sleep_for(std::chrono::nanoseconds(ns));
  }

  void spin(std::shared_ptr<lwrcl::Node> node)
  {
    if (node) node->spin();
  }

  void spin_some(std::shared_ptr<lwrcl::Node> node)
  {
    if (node) node->spin_some();
  }
} // namespace lwrcl
