#include "core/executor.hpp"
#include <dds/dds.h>
#include "lwrcl.hpp"
#include "../../../common/src/sim_time_support.hpp"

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

#include <fstream>
#include <sstream>

#include <sys/socket.h>
#include <sys/un.h>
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

    dds::core::Duration to_cyclonedds_duration(std::chrono::nanoseconds timeout)
    {
      if (timeout.count() <= 0)
      {
        return dds::core::Duration(0, 0);
      }
      const auto seconds = std::chrono::duration_cast<std::chrono::seconds>(timeout);
      const auto nanoseconds = timeout - seconds;
      return dds::core::Duration(
          static_cast<int32_t>(seconds.count()),
          static_cast<uint32_t>(nanoseconds.count()));
    }

    bool file_exists(const char *path)
    {
      return path != nullptr && ::access(path, R_OK) == 0;
    }

    bool config_uses_iceoryx(const char *path)
    {
      std::ifstream file(path);
      std::stringstream xml;
      xml << file.rdbuf();
      return xml.str().find("psmx_iox") != std::string::npos;
    }

    // iceoryx 2.x clients reach RouDi through the datagram Unix domain socket
    // /tmp/roudi on every POSIX platform (Linux, macOS, QNX). connect() only
    // succeeds while RouDi is bound to it.
    bool iceoryx_roudi_running()
    {
      const int fd = ::socket(AF_UNIX, SOCK_DGRAM, 0);
      if (fd < 0)
      {
        return false;
      }
      sockaddr_un addr{};
      addr.sun_family = AF_UNIX;
      static const char roudi_path[] = "/tmp/roudi";
      std::copy(roudi_path, roudi_path + sizeof(roudi_path), addr.sun_path);
      const bool running =
          ::connect(fd, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) == 0;
      ::close(fd);
      return running;
    }

    // Use lwrcl's CycloneDDS profile, which turns on the iceoryx PSMX
    // (shared-memory zero copy), unless CYCLONEDDS_URI is already set. An
    // iceoryx participant waits for RouDi forever, so the profile is only
    // used while RouDi runs; otherwise CycloneDDS runs without shared memory.
    void configure_cyclonedds_shm_once()
    {
      static std::once_flag init_flag;
      std::call_once(init_flag, []() {
        if (std::getenv("CYCLONEDDS_URI") != nullptr)
        {
          return;
        }
        static const char *config_candidates[] = {
            "/opt/qnx/cyclonedds-libs/etc/cyclonedds-lwrcl.xml",
            "/opt/cyclonedds-libs/etc/cyclonedds-lwrcl.xml",
            "/opt/qnx/cyclonedds/etc/cyclonedds-lwrcl.xml",
            "/opt/cyclonedds/etc/cyclonedds-lwrcl.xml",
            "./cyclonedds-lwrcl.xml",
        };
        for (const char *candidate : config_candidates)
        {
          if (!file_exists(candidate))
          {
            continue;
          }
          if (config_uses_iceoryx(candidate) && !iceoryx_roudi_running())
          {
            std::cerr << "[lwrcl] iceoryx RouDi is not running: CycloneDDS starts without "
                         "shared memory. Start iox-roudi for zero-copy transport ("
                      << candidate << ")." << std::endl;
            return;
          }
          std::string uri = std::string("file://") + candidate;
          ::setenv("CYCLONEDDS_URI", uri.c_str(), 0);
          return;
        }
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
    SingleThreadedExecutor::SingleThreadedExecutor() : stop_flag_(true) {}

    SingleThreadedExecutor::~SingleThreadedExecutor()
    {
      cancel();
      clear();
    }

    void SingleThreadedExecutor::add_node(Node::SharedPtr node)
    {
      if (node == nullptr)
      {
        throw std::runtime_error("Error: Node pointer is null, cannot add to executor.");
      }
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
        if (node != nullptr) node->stop_spin();
      }
      nodes_.clear();
      stop_flag_.store(true, std::memory_order_release);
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
        if (node != nullptr) node->stop_spin();
      }
    }

    void SingleThreadedExecutor::spin()
    {
      if (cancel_requested_.exchange(false, std::memory_order_acq_rel)) return;
      stop_flag_.store(false, std::memory_order_release);
      while (!global_stop_flag.load(std::memory_order_acquire) &&
             !stop_flag_.load(std::memory_order_acquire))
      {
        bool did_work = false;
        std::vector<Node::SharedPtr> nodes_snapshot;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          nodes_snapshot = nodes_;
        }
        for (const auto &node : nodes_snapshot)
        {
          if (node != nullptr && !node->closed_.load(std::memory_order_acquire))
          {
            if (node->try_spin_some()) did_work = true;
          }
        }
        if (!did_work)
        {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      }
    }

    void SingleThreadedExecutor::spin_some()
    {
      core::dispatch_nodes(mutex_, nodes_, [](const Node::SharedPtr &node) {
        if (node && !node->closed_.load(std::memory_order_acquire)) lwrcl::spin_some(node);
      });
    }

    MultiThreadedExecutor::MultiThreadedExecutor(size_t number_of_threads)
        : stop_flag_(true), configured_threads_(number_of_threads) {}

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
      if (node == nullptr)
      {
        throw std::runtime_error("Error: Node pointer is null, cannot add to executor.");
      }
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
      core::dispatch_nodes(mutex_, nodes_, [](const Node::SharedPtr &node) {
        if (node && !node->closed_.load(std::memory_order_acquire)) lwrcl::spin_some(node);
      });
    }

    int MultiThreadedExecutor::get_number_of_threads() const
    {
      const size_t active = active_threads_.load(std::memory_order_acquire);
      if (active > 0) return static_cast<int>(active);
      if (configured_threads_ > 0) return static_cast<int>(configured_threads_);
      std::lock_guard<std::mutex> lock(mutex_);
      return static_cast<int>(nodes_.size());
    }
  } // namespace executors

  // -------------------------------------------------------------------------
  // Node constructors & factories
  // -------------------------------------------------------------------------
  Node::Node(int domain_id, const std::string &name, const std::string &ns, const NodeOptions &options)
      : closed_(false),
        participant_(nullptr),
        callback_mutex_(std::make_shared<std::mutex>()),
        clock_(std::make_shared<Clock>(Clock::ClockType::ROS_TIME)),
        name_(name),
        namespace_(ns),
        node_options_(options)
  {
    configure_cyclonedds_shm_once();
    try
    {
      participant_ = std::make_shared<dds::domain::DomainParticipant>(domain_id);
    }
    catch (const dds::core::Exception &e)
    {
      throw std::runtime_error("Failed to create CycloneDDS DomainParticipant: " + std::string(e.what()));
    }
    register_active_node(this);
    init_sim_time();
  }

  Node::Node(int domain_id) : Node(domain_id, "lwrcl_default_node", "", NodeOptions()) {}
  Node::Node(int domain_id, const std::string &name) : Node(domain_id, name, "", NodeOptions()) {}
  Node::Node(int domain_id, const std::string &name, const std::string &ns) : Node(domain_id, name, ns, NodeOptions()) {}
  Node::Node(const std::string &name) : Node(get_default_domain_id(), name, "", NodeOptions()) {}
  Node::Node(const std::string &name, const std::string &ns) : Node(get_default_domain_id(), name, ns, NodeOptions()) {}
  Node::Node(const std::string &name, const std::string &ns, const NodeOptions &options)
      : Node(get_default_domain_id(), name, ns, options) {}

  Node::Node(std::shared_ptr<dds::domain::DomainParticipant> participant)
      : Node(std::move(participant), "lwrcl_default_node", "") {}

  Node::Node(std::shared_ptr<dds::domain::DomainParticipant> participant, const std::string &name)
      : Node(std::move(participant), name, "") {}

  Node::Node(
      std::shared_ptr<dds::domain::DomainParticipant> participant,
      const std::string &name, const std::string &ns)
      : closed_(false),
        participant_(std::move(participant)),
        callback_mutex_(std::make_shared<std::mutex>()),
        clock_(std::make_shared<Clock>(Clock::ClockType::ROS_TIME)),
        name_(name),
        namespace_(ns),
        node_options_()
  {
    if (!participant_)
    {
      throw std::invalid_argument("DomainParticipant shared_ptr must not be null");
    }
    register_active_node(this);
    init_sim_time();
  }

  Node::~Node()
  {
    unregister_active_node(this);
    shutdown();
  }

  std::shared_ptr<Node> Node::make_shared(int domain_id) { return std::make_shared<Node>(domain_id); }
  std::shared_ptr<Node> Node::make_shared(int domain_id, const std::string &name) { return std::make_shared<Node>(domain_id, name); }
  std::shared_ptr<Node> Node::make_shared(int domain_id, const std::string &name, const std::string &ns) { return std::make_shared<Node>(domain_id, name, ns); }
  std::shared_ptr<Node> Node::make_shared(int domain_id, const std::string &name, const std::string &ns, const NodeOptions &options) { return std::make_shared<Node>(domain_id, name, ns, options); }
  std::shared_ptr<Node> Node::make_shared(const std::string &name) { return std::make_shared<Node>(name); }
  std::shared_ptr<Node> Node::make_shared(const std::string &name, const std::string &ns) { return std::make_shared<Node>(name, ns); }
  std::shared_ptr<Node> Node::make_shared(const std::string &name, const std::string &ns, const NodeOptions &options) { return std::make_shared<Node>(name, ns, options); }
  std::shared_ptr<Node> Node::make_shared(std::shared_ptr<dds::domain::DomainParticipant> participant) { return std::make_shared<Node>(std::move(participant)); }
  std::shared_ptr<Node> Node::make_shared(std::shared_ptr<dds::domain::DomainParticipant> participant, const std::string &name) { return std::make_shared<Node>(std::move(participant), name); }
  std::shared_ptr<Node> Node::make_shared(std::shared_ptr<dds::domain::DomainParticipant> participant, const std::string &name, const std::string &ns) { return std::make_shared<Node>(std::move(participant), name, ns); }

  std::shared_ptr<dds::domain::DomainParticipant> Node::get_participant() const { return participant_; }
  const char *Node::get_name() const { return name_.c_str(); }
  const char *Node::get_namespace() const { return namespace_.c_str(); }

  static std::string compute_fully_qualified_name(const std::string &namespace_, const std::string &name_)
  {
    if (namespace_.empty() || namespace_ == "/") return "/" + name_;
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
      try { stop_guard_->trigger_value(true); }
      catch (...) {}
    }
  }

  void Node::spin()
  {
    stop_flag_.store(false, std::memory_order_release);

    dds::core::cond::GuardCondition wakeup_guard;
    dds::core::cond::WaitSet unified_ws;
    unified_ws += wakeup_guard;
    {
      std::lock_guard<std::mutex> lock(stop_guard_mutex_);
      stop_guard_ = &wakeup_guard;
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
        sub->detach_from_waitset(unified_ws);
      }
      try { unified_ws -= wakeup_guard; } catch (...) {}
    };

    auto sync_subscriptions = [&]() {
      std::lock_guard<std::mutex> lock(entity_list_mutex_);
      for (auto &sub : subscription_list_)
      {
        if (sub && attached_set.insert(sub.get()).second)
        {
          sub->add_to_waitset(unified_ws);
          attached_subs.push_back(sub);
        }
      }
    };

    try
    {
      std::vector<std::shared_ptr<ITimerBase>> timers;
      uint64_t synced_gen = ~uint64_t{0};
      while (!closed_.load(std::memory_order_acquire) &&
             !global_stop_flag.load(std::memory_order_acquire) &&
             !stop_flag_.load(std::memory_order_acquire))
      {
        // Reset the wakeup first so an entity added after the generation check still wakes the wait below.
        wakeup_guard.trigger_value(false);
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
          const auto wait_ns = timer_wait_timeout(timers).count();
          const dds_duration_t dds_timeout = wait_ns <= 0 ? 0 : static_cast<dds_duration_t>(wait_ns);
          const dds_return_t rc = dds_waitset_wait(
              unified_ws.delegate()->get_ddsc_entity(), nullptr, 0, dds_timeout);
          if (closed_.load(std::memory_order_acquire) ||
              global_stop_flag.load(std::memory_order_acquire) ||
              stop_flag_.load(std::memory_order_acquire))
          {
            break;
          }
          if (rc > 0)
          {
            for (auto &sub : attached_subs)
            {
              (void)sub->invoke_if_data();
            }
          }
        }
        catch (const dds::core::TimeoutError &)
        {
        }
        catch (const dds::core::Exception &e)
        {
          std::cerr << "DDS Exception in Node::spin: " << e.what() << std::endl;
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
          try { (void)timer->execute_if_ready(); }
          catch (const std::exception &e) { std::cerr << "Exception in timer execution: " << e.what() << std::endl; }
          catch (...) { std::cerr << "Unknown exception in timer execution." << std::endl; }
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
    bool did_work = false;
    std::vector<std::shared_ptr<ISubscription>> subs_snapshot;
    {
      std::lock_guard<std::mutex> lock(entity_list_mutex_);
      for (auto &sub : subscription_list_)
      {
        if (sub) subs_snapshot.push_back(sub);
      }
    }
    for (auto &sub : subs_snapshot)
    {
      if (sub->invoke_if_data()) did_work = true;
    }
    std::vector<std::shared_ptr<ITimerBase>> timers;
    {
      std::lock_guard<std::mutex> lock(timer_list_mutex_);
      for (auto &timer : timer_list_)
      {
        if (timer) timers.push_back(timer);
      }
    }
    for (auto &timer : timers)
    {
      if (timer->execute_if_ready()) did_work = true;
    }
    return did_work;
  }

  void Node::spin_some() { try_spin_some(); }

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
    notify_spin_wakeup();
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

    std::forward_list<std::shared_ptr<IPublisher>> pubs;
    std::forward_list<std::shared_ptr<ISubscription>> subs;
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
  Parameter Node::declare_parameter_impl(const std::string &name, const Parameter &default_param)
  {
    const std::string fq_name = get_fully_qualified_name();
    const std::string node_name = get_name();

    Parameter override_param;
    const bool overridden = find_parameter_override(
        node_options_.parameter_overrides(), fq_name, node_name, name, override_param);

    std::lock_guard<std::mutex> local_lock(parameters_mutex_);
    if (name == "use_sim_time")
    {
      // Declared by the node itself; keep the value that drives the clock.
      auto it = parameters_.find(name);
      if (it != parameters_.end()) return it->second;
    }
    Parameter chosen = overridden ? override_param : default_param;
    parameters_[name] = chosen;
    return chosen;
  }

  void Node::set_parameters(const std::vector<std::shared_ptr<ParameterBase>> &parameters)
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    for (const auto &param : parameters)
    {
      if (!param) throw std::runtime_error("Parameter pointer is null");
      auto parameter = std::dynamic_pointer_cast<Parameter>(param);
      if (!parameter) throw std::runtime_error("Parameter type is invalid");
      const std::string &param_name = parameter->get_name();
      if (!node_options_.allow_undeclared_parameters() &&
          parameters_.find(param_name) == parameters_.end())
      {
        throw std::runtime_error("Parameter not found: " + param_name);
      }
      parameters_[param_name] = *parameter;
    }
    for (const auto &param : parameters)
    {
      if (auto typed = std::dynamic_pointer_cast<Parameter>(param)) on_parameter_set(*typed);
    }
  }

  void Node::set_parameters(const std::vector<Parameter> &parameters)
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    for (const auto &param : parameters)
    {
      const std::string &param_name = param.get_name();
      if (!node_options_.allow_undeclared_parameters() &&
          parameters_.find(param_name) == parameters_.end())
      {
        throw std::runtime_error("Parameter not found: " + param_name);
      }
      parameters_[param_name] = param;
    }
    for (const auto &param : parameters) on_parameter_set(param);
  }

  bool Node::declare_parameter(const std::string &name, const bool &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_bool();
  }
  int Node::declare_parameter(const std::string &name, const int &default_value)
  {
    return static_cast<int>(declare_parameter_impl(name, Parameter(name, default_value)).as_int());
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
    return declare_parameter_impl(name, Parameter(name, default_value)).as_string();
  }
  std::vector<bool> Node::declare_parameter(const std::string &name, const std::vector<bool> &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_bool_array();
  }
  std::vector<int> Node::declare_parameter(const std::string &name, const std::vector<int> &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_int32_array();
  }
  std::vector<int64_t> Node::declare_parameter(const std::string &name, const std::vector<int64_t> &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_int64_array();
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
    if (it != parameters_.end()) return it->second;
    throw std::runtime_error("Parameter not found: " + name);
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
    out = it->second.as_int32_array();
    return true;
  }
  bool Node::get_parameter(const std::string &name, std::vector<int64_t> &out) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    out = it->second.as_int64_array();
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

  // -------------------------------------------------------------------------
  // Global runtime API
  // -------------------------------------------------------------------------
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
    if (node == nullptr) throw std::runtime_error("Node pointer is invalid!");
    if (!node->closed_.load(std::memory_order_acquire)) node->spin();
  }

  void stop_spin()
  {
    global_stop_flag.store(true, std::memory_order_release);
    wake_all_active_nodes();
  }

  void spin_some(std::shared_ptr<Node> node)
  {
    if (node == nullptr) throw std::runtime_error("Node pointer is invalid!");
    if (!node->closed_.load(std::memory_order_acquire)) node->spin_some();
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
