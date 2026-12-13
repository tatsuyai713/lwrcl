#pragma once

#ifndef __linux__
#error "Native IPC requires Linux"
#endif
#define LWRCL_NATIVE_IPC 1
#define LWRCL_NATIVE_RUNTIME 1
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <forward_list>
#include <functional>
#include <future>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#include <org/eclipse/cyclonedds/core/cdr/basic_cdr_ser.hpp>

#include "core/node_entities.hpp"
#include "clock_time_duration.hpp"
#include "logger.hpp"
#include "parameter.hpp"
#include "qos.hpp"
#include "rate.hpp"
#include "serialized_message.hpp"
#include "timer.hpp"

#include "transport/route_config.hpp"
#include "core/polling_wait_set.hpp"
#include <dds/topic/TopicTraits.hpp>

namespace lwrcl
{
#include "core/cdr_serialization.inc"
#include "core/subscription_loan.inc"
}
#include "transport/idl.hpp"

namespace lwrcl
{
  class Node;
  bool ok(void);
  void spin(std::shared_ptr<lwrcl::Node> node);
  void init(int argc, char *argv[]);
  void shutdown(void);
  void stop_spin(void);
  void sleep_for(const lwrcl::Duration &duration);
  void spin_some(std::shared_ptr<lwrcl::Node> node);
  template <class T> using Publisher = lwrcl::inprocess::Publisher<T>;
  template <class T> using Subscription = lwrcl::inprocess::Subscription<T>;
  template <class T> using LoanedMessage = lwrcl::native::Loan<T>;
  template <class T> using Client = lwrcl::native::Client<T>;
  template <class T> using Service = Subscription<lwrcl::native::rpc::Envelope<typename T::Request>>;
  using WaitSet = lwrcl::core::PollingWaitSet<Subscription, lwrcl::SubscriptionHolder, lwrcl::ok>;


  class Node : public std::enable_shared_from_this<Node>,
               public core::ExecutorSource,
               public core::NodeEntities<Node, Service, Client>
  {
    friend class core::NodeEntities<Node, Service, Client>;
    using Graph = lwrcl::native::Context;

    static std::shared_ptr<Graph> context(int domain)
    {
      static std::mutex mutex;
      static std::map<int, std::weak_ptr<Graph>> graphs;
      std::lock_guard<std::mutex> lock(mutex);
      if (auto graph = graphs[domain].lock()) return graph;
      std::shared_ptr<Graph> graph;
      const auto suffix = "-" + std::to_string(domain);
      if (auto file = std::getenv("LWRCL_NATIVE_CONFIG"))
      {
        auto config = YAML::LoadFile(file);
        auto dir = config["lwrcl"]["ipc_directory"];
        dir = dir.as<std::string>() + suffix;
        graph = lwrcl::native::context_from_yaml(config);
      }
      else
      {
        auto dir = std::getenv("LWRCL_IPC_DIR");
        std::string path = dir ? dir : "/tmp/lwrcl-" + std::to_string(geteuid());
        graph = std::make_shared<Graph>(path + suffix);
      }
      graphs[domain] = graph;
      return graph;
    }


    int domain_;
    std::shared_ptr<native::Node> transport_;
    std::string resolve(const std::string &name) const
    {
      if (name.empty()) throw std::invalid_argument("Missing topic or service name");
      if (name.front() == '/') return name;
      std::string ns = get_namespace();
      if (ns.empty() || ns.front() != '/') ns.insert(0, "/");
      if (ns.back() != '/') ns += "/";
      return ns + name;
    }

    std::atomic<bool> wake_only_{false};
    bool dispatch_pending() override
    {
      return transport_->dispatch(wake_only_.exchange(false, std::memory_order_relaxed)) != 0;
    }
    void interrupt_wait() override { transport_->wait_set().notify(); }
    void wait_for_events(std::chrono::nanoseconds timeout) override
    {
      auto ms = std::chrono::ceil<std::chrono::milliseconds>(timeout);
      bool wake_only = false;
      if (transport_->wait_set().wait(ms, &wake_only).kind() == lwrcl::WaitResultKind::Error)
        lwrcl::native::checked(-1, "epoll_wait");
      wake_only_.store(wake_only, std::memory_order_relaxed);
    }

  public:
    using SharedPtr = std::shared_ptr<Node>;
#include "core/node_options.inc"
    const std::string &get_name() const;
    const std::string &get_namespace() const;
    std::string get_fully_qualified_name() const;
    Logger get_logger() const;
    const NodeOptions &get_node_options() const;
    template <class... Args>
    static SharedPtr make_shared(Args &&...args)
    {
      return std::make_shared<Node>(std::forward<Args>(args)...);
    }

    template <class T, class Q, class... Args>
    auto create_publisher(const std::string &topic, const Q &qos, Args &&...)
    {
      return transport_->create_publisher<T>(resolve(topic), qos);
    }

    template <class T, class Q, class Callback, class... Args>
    auto create_subscription(const std::string &topic, const Q &qos, Callback &&cb, Args &&...)
    {
      return transport_->create_subscription<T>(resolve(topic), qos, std::forward<Callback>(cb));
    }

    template <class T, class Callback, class... Args>
    auto create_service(const std::string &name, Callback &&cb, Args &&...)
    {
      return transport_->create_service<T>(resolve(name), std::forward<Callback>(cb));
    }

    template <class T, class... Args>
    auto create_client(const std::string &name, Args &&...)
    {
      return transport_->create_client<T>(resolve(name));
    }
    friend void lwrcl::spin(std::shared_ptr<Node> node);
    friend void lwrcl::spin_some(std::shared_ptr<Node> node);

    virtual void shutdown();
    virtual Clock::SharedPtr get_clock() const;
    Time now() const { return get_clock()->now(); }

    explicit Node(int domain_id);
    Node(int domain_id, const std::string &name);
    Node(int domain_id, const std::string &name, const std::string &ns);
    Node(int domain_id, const std::string &name, const std::string &ns, const NodeOptions &options);
    explicit Node(const std::string &name);
    Node(const std::string &name, const std::string &ns);
    Node(const std::string &name, const std::string &ns, const NodeOptions &options);
    Node(const std::string &name, const NodeOptions &options) : Node(name, "", options) {}
    virtual ~Node();
    Node(const Node &) = delete;
    Node &operator=(const Node &) = delete;
    Node(Node &&) = delete;
    Node &operator=(Node &&) = delete;


#include "core/parameters.inc"
    std::atomic<bool> closed_{false};
    void stop_spin();
    bool try_spin_some();

  private:
    // Simulation time (use_sim_time): when enabled, a hidden node subscribes
    // to /clock on its own thread and drives this node's ROS_TIME clock.
    void init_sim_time();
    void apply_use_sim_time(bool enable);
    void on_parameter_set(const Parameter &param);
    void wake_for_clock_update();
    std::mutex sim_time_mutex_;
    std::shared_ptr<void> sim_time_source_;

    virtual void spin();
    virtual void spin_some();
    void notify_spin_wakeup();
    Parameter declare_parameter_impl(const std::string &name, const Parameter &default_param);
    std::shared_ptr<std::mutex> callback_mutex_;
    Clock::SharedPtr clock_;
    std::string name_;
    std::string namespace_;
    NodeOptions node_options_;
    std::atomic<bool> stop_flag_{false};
    std::atomic<uint64_t> entity_generation_{0};
    std::forward_list<std::shared_ptr<ITimerBase>> timer_list_;
    mutable std::mutex timer_list_mutex_;
    mutable std::mutex parameters_mutex_;
    Parameters parameters_;

  };
#include "core/executors.inc"
#include "core/future.inc"
#include "core/spin_future.inc"
} // namespace lwrcl
