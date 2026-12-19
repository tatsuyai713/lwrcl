#include "core/executor.hpp"
#include "lwrcl.hpp"
#include "core/parameter_msg.hpp"
#include "../../common/src/sim_time_support.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <map>
#include <set>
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


    int default_domain()
    {
      const char *value = std::getenv("ROS_DOMAIN_ID");
      if (!value) return 0;
      size_t end = 0;
      int domain = std::stoi(value, &end);
      if (domain < 0 || value[end]) throw std::invalid_argument("Invalid ROS_DOMAIN_ID");
      return domain;
    }
  }
#include "../../common/src/executors.inc"
  Node::Node(int domain_id) : Node(domain_id, "lwrcl_node", "/", NodeOptions()) {}
  Node::Node(int domain_id, const std::string &name) : Node(domain_id, name, "/", NodeOptions()) {}
  Node::Node(int domain_id, const std::string &name, const std::string &ns)
      : Node(domain_id, name, ns, NodeOptions()) {}

  Node::Node(int domain_id, const std::string &name, const std::string &ns, const NodeOptions &options)
      : domain_(options.lwrcl_context_graph().own ? static_cast<int>(options.lwrcl_context_graph().domain_id)
                                                  : domain_id < 0 ? default_domain() : domain_id),
        enclave_(options.lwrcl_context_graph().own && !options.lwrcl_context_graph().enclave.empty()
                     ? options.lwrcl_context_graph().enclave
                     : "/"),
        transport_(std::make_shared<native::Node>(context(domain_, enclave_))),
        callback_mutex_(std::make_shared<std::mutex>()),
        clock_(std::make_shared<Clock>(options.clock_type())),
        name_(core::node_identity(name, ns, options).first),
        namespace_(core::node_identity(name, ns, options).second),
        node_options_(options)
  {
    if (options.lwrcl_context_graph().own && !options.lwrcl_context_graph().valid)
      throw std::runtime_error("The context of node '" + name + "' is not initialized");
    init_parameter_overrides();
    init_sim_time();
    register_active_node(this);
    start_parameter_infrastructure();
  }

  Node::Node(const std::string &name)
      : Node(default_domain(), name, "/", NodeOptions()) {}
  Node::Node(const std::string &name, const std::string &ns)
      : Node(default_domain(), name, ns, NodeOptions()) {}
  Node::Node(const std::string &name, const std::string &ns, const NodeOptions &options)
      : Node(default_domain(), name, ns, options) {}
  Node::~Node()
  {
    unregister_active_node(this);
    shutdown();
  }


#include "../../common/src/node_accessors.inc"

  size_t Node::count_endpoints(core::EndpointKind kind, const std::string &topic) const
  {
    size_t count = 0;
    std::vector<std::string> channels;
    core::LocalGraph::instance().for_each_endpoint([&](const core::LocalGraph::Endpoint &e) {
      if (e.topic != topic) return;
      if (e.kind == kind) ++count;
      if (!e.channel.empty() && std::find(channels.begin(), channels.end(), e.channel) == channels.end())
        channels.push_back(e.channel);
    });
    // Other processes: their sockets in the IPC directory, for the types used here. The scan is
    // cached per key until the directory changes, at most native::peer_count_ttl.
    try
    {
      if (const auto *domain = context(domain_, enclave_)->domain())
      {
        for (const auto &channel : channels)
        {
          const auto key = kind == core::EndpointKind::Publisher ? "writer:" + channel : channel;
          native::PeerCountCache *cache = nullptr;
          {
            std::lock_guard<std::mutex> lock(peer_counts_mutex_);
            auto &slot = peer_counts_[key];
            if (!slot) slot = std::make_unique<native::PeerCountCache>();
            cache = slot.get();
          }
          count += domain->live_peer_count(key, *cache);
        }
      }
    }
    catch (const std::exception &)
    {
    }
    return count;
  }
  void Node::apply_use_sim_time(bool enable)
  {
    std::shared_ptr<void> released;
    std::lock_guard<std::mutex> lock(sim_time_mutex_);
    if (enable == bool(sim_time_source_) || closed_) return;
    if (enable)
      sim_time_source_ = std::make_shared<detail::SimTimeSource<Node>>(
          domain_, name_, get_namespace(), clock_);
    else
      released = std::move(sim_time_source_);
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

  void Node::notify_spin_wakeup() { interrupt_wait(); }
  void Node::wake_for_clock_update() { interrupt_wait(); }

  void Node::shutdown()
  {
    if (closed_.exchange(true, std::memory_order_acq_rel)) return;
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

  }

  bool Node::try_spin_some()
  {
    if (closed_) return false;
    std::vector<std::shared_ptr<ITimerBase>> timers;
    {
      std::lock_guard<std::mutex> lock(timer_list_mutex_);
      timers.assign(timer_list_.begin(), timer_list_.end());
    }
    bool work = transport_->spin_some() != 0;
    for (const auto &timer : timers) work |= timer->execute_if_ready();
    return work;
  }

  void Node::spin_some() { try_spin_some(); }

  void Node::wait_for_work(std::chrono::nanoseconds timeout)
  {
    if (closed_ || global_stop_flag.load(std::memory_order_acquire)) return;
    std::vector<std::shared_ptr<ITimerBase>> timers;
    {
      std::lock_guard<std::mutex> lock(timer_list_mutex_);
      timers.assign(timer_list_.begin(), timer_list_.end());
    }
    const auto wait_dur = std::min(timeout, timer_wait_timeout(timers));
    if (wait_dur <= std::chrono::nanoseconds::zero()) return;
    // The wait set is readable for queued in-process samples, IPC sockets and interrupt_wait().
    wait_for_events(wait_dur);
    // try_spin_some() collects from the sockets anyway.
    wake_only_.store(false, std::memory_order_relaxed);
  }
  void Node::spin()
  {
    stop_flag_ = false;
    run(closed_, stop_flag_, global_stop_flag, timer_list_mutex_, timer_list_, timer_wait_timeout);
  }
#include "../../common/src/node_runtime.inc"
#include "../../common/src/parameter_runtime.inc"
} // namespace lwrcl
