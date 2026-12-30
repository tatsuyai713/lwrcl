#include "core/entity_snapshot.hpp"
#include "core/executor.hpp"
#include "lwrcl.hpp"
#include "runtime_features.hpp"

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

    template<class Timers>
    std::chrono::nanoseconds timer_wait_timeout(const Timers &timers)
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
    start_discovery();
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


  void Node::notify_spin_wakeup() { interrupt_wait(); }
  void Node::wake_for_clock_update() { interrupt_wait(); }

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

  }

  bool Node::try_spin_one()
  {
    if (closed_) return false;
    const core::EntitySnapshot<ITimerBase> timers(timer_list_mutex_, timer_list_);
    // The transport rotates its own readers, including service requests and replies.
    return core::dispatch_one(next_entity_, timers.size() + 1, [&](size_t index) {
      return index == 0 ? transport_->spin_one() : timers[index - 1]->execute_if_ready();
    });
  }

  bool Node::try_spin_some()
  {
    if (closed_) return false;
    const core::EntitySnapshot<ITimerBase> timers(timer_list_mutex_, timer_list_);
    bool work = transport_->spin_some() != 0;
    for (const auto &timer : timers) work |= timer->execute_if_ready();
    return work;
  }

  void Node::spin_some() { try_spin_some(); }

  void Node::wait_for_work(std::chrono::nanoseconds timeout)
  {
    if (closed_ || global_stop_flag.load(std::memory_order_acquire)) return;
    const core::EntitySnapshot<ITimerBase> timers(timer_list_mutex_, timer_list_);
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
    run(closed_, stop_flag_, global_stop_flag, timer_list_mutex_, timer_list_,
        [](const auto &timers) { return timer_wait_timeout(timers); });
  }
#include "../../common/src/node_runtime.inc"
#include "../../common/src/parameter_runtime.inc"
} // namespace lwrcl
