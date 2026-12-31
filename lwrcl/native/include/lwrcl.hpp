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
#include "core/entity_snapshot.hpp"
#include <functional>
#include <future>
#include <iostream>
#include <map>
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

#include "core/future.hpp"
#include "core/node_entities.hpp"
#include "core/node_interfaces_fwd.hpp"
#include "clock_time_duration.hpp"
#include "logger.hpp"
#include "parameter.hpp"
#include "core/parameter_types.hpp"
#include "core/graph_types.hpp"
#include "qos.hpp"
#include "rate.hpp"
#include "serialized_message.hpp"
#include "callback_helpers.hpp"
#include "timer.hpp"

#include "transport/route_config.hpp"
#include "core/polling_wait_set.hpp"
#include <dds/topic/TopicTraits.hpp>

namespace lwrcl
{
#include "core/cdr_serialization.inc"
#include "core/serialized_passthrough.inc"
#include "core/subscription_loan.inc"
}
#include "transport/idl.hpp"
#include "core/discovery.hpp"

#if LWRCL_HAS_GRAPH_DISCOVERY
#include "native_discovery.hpp"
#else
namespace lwrcl::native
{
  template <class Node>
  class Discovery : public core::NoDiscovery {};
}
#endif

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
  template <class T> using Service = lwrcl::native::Service<T>;
  using WaitSet = lwrcl::core::PollingWaitSet<Subscription, lwrcl::SubscriptionHolder, lwrcl::ok>;
  // Declared for source compatibility only: Node::create_generic_* throws on Native.
  class GenericPublisher
  {
  public:
    using SharedPtr = std::shared_ptr<GenericPublisher>;
    GenericPublisher() = delete;
    void publish(const SerializedMessage &) { throw std::runtime_error("GenericPublisher is not supported on Native"); }
    std::string get_topic_name() const { return {}; }
    size_t get_subscription_count() const { return 0; }
  };
  class GenericSubscription
  {
  public:
    using SharedPtr = std::shared_ptr<GenericSubscription>;
    GenericSubscription() = delete;
    std::string get_topic_name() const { return {}; }
    size_t get_publisher_count() const { return 0; }
  };


  class Node : public std::enable_shared_from_this<Node>,
               public core::ExecutorSource,
               public core::NodeEntities<Node, Service, Client, native::Discovery<Node>>
  {
    friend class core::NodeEntities<Node, Service, Client, native::Discovery<Node>>;
    friend class native::Discovery<Node>;
    using Graph = lwrcl::native::Context;

    // enclave: "/" the graph of the middleware configuration, else the base path of the graph's
    // directory (NodeOptions::context() with "--ros-args --enclave <name>", see rclcpp/context.hpp).
    static std::shared_ptr<Graph> context(int domain, const std::string &enclave = "/")
    {
      static std::mutex mutex;
      static std::map<std::pair<int, std::string>, std::weak_ptr<Graph>> graphs;
      std::lock_guard<std::mutex> lock(mutex);
      if (auto graph = graphs[{domain, enclave}].lock()) return graph;
      std::shared_ptr<Graph> graph;
      const auto suffix = "-" + std::to_string(domain);
      if (enclave != "/")
      {
        if (enclave.empty() || enclave.front() != '/')
          throw std::invalid_argument("Native IPC enclave must be absolute: " + enclave);
        graph = std::make_shared<Graph>(enclave + suffix);
      }
      else if (auto file = std::getenv("LWRCL_NATIVE_CONFIG"))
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
      graphs[{domain, enclave}] = graph;
      return graph;
    }


    int domain_;
    std::string enclave_;
    std::shared_ptr<native::Node> transport_;
    // As rclcpp: validated, expanded ("~/x", "{node}", relative names, sub-namespace) and remapped.
    std::string resolve(const std::string &name, bool is_service = false) const
    {
      return lwrcl_resolve_name(name, is_service);
    }

    std::atomic<bool> wake_only_{false};
    std::atomic<bool> wake_ready_{true};
    bool dispatch_pending() override
    {
      const auto wake_only = wake_only_.exchange(false, std::memory_order_relaxed);
      return transport_->dispatch(wake_only, wake_ready_.exchange(true, std::memory_order_relaxed)) != 0;
    }
    void interrupt_wait() override { transport_->wait_set().notify(); }
    void wait_for_events(std::chrono::nanoseconds timeout) override
    {
      auto ms = std::chrono::ceil<std::chrono::milliseconds>(timeout);
      bool wake_only = false;
      bool ready = false;
      if (transport_->wait_set().wait(ms, &wake_only, &ready).kind() == lwrcl::WaitResultKind::Error)
        lwrcl::native::checked(-1, "epoll_wait");
      wake_ready_.store(ready, std::memory_order_relaxed);
      wake_only_.store(wake_only, std::memory_order_relaxed);
    }

  public:
    using SharedPtr = std::shared_ptr<Node>;
#include "core/node_options.inc"
    // As rclcpp: C strings that stay valid for the life of the node.
    const char *get_name() const;
    const char *get_namespace() const;
    const char *get_fully_qualified_name() const;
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
      const auto resolved = resolve(topic);
      auto &owner = lwrcl_entity_owner(); // the parent of a sub-node
      auto publisher = owner.transport_->create_publisher<T>(resolved, qos);
      owner.register_endpoint<T>(core::EndpointKind::Publisher, resolved, publisher);
      return publisher;
    }

    template <class T, class Q, class Callback, class... Args>
    auto create_subscription(const std::string &topic, const Q &qos, Callback &&cb, Args &&...args)
    {
      using Fn = std::decay_t<Callback>;
      if constexpr (!std::is_same<T, SerializedMessage>::value && ::lwrcl::detail::serialized_callback_v<Fn>)
      {
        // rclcpp: a typed subscription whose callback takes the CDR of each sample.
        return create_subscription<T>(topic, qos,
            [fn = Fn(std::forward<Callback>(cb))](const T &msg, const MessageInfo &info) mutable {
              ::lwrcl::detail::call_serialized<T>(fn, msg, info);
            }, std::forward<Args>(args)...);
      }
      else
      {
      const auto resolved = resolve(topic);
      // Callback group (SubscriptionOptions::callback_group): the default group uses the node's
      // mutex, taken only when several threads dispatch this node (MultiThreadedExecutor).
      auto &owner = lwrcl_entity_owner();
      auto group = owner.lwrcl_entity_group(::lwrcl::detail::group_of(args...));
      auto mutex = group ? group->lwrcl_callback_mutex() : owner.callback_mutex_;
      auto subscription = owner.transport_->create_subscription<T>(resolved, qos, std::forward<Callback>(cb), group, mutex);
      owner.register_endpoint<T>(core::EndpointKind::Subscription, resolved, subscription);
      return subscription;
      }
    }

    // rclcpp generic (type-name) topics need CDR on the wire; Native IPC carries typed samples.
    template <class... Args>
    std::shared_ptr<GenericPublisher> create_generic_publisher(const std::string &topic, const std::string &type,
                                                               Args &&...)
    {
      throw std::runtime_error("create_generic_publisher('" + topic + "', '" + type +
                               "') is not supported by the LWRCL Native transport (use Zenoh)");
    }
    template <class... Args>
    std::shared_ptr<GenericSubscription> create_generic_subscription(const std::string &topic,
                                                                     const std::string &type, Args &&...)
    {
      throw std::runtime_error("create_generic_subscription('" + topic + "', '" + type +
                               "') is not supported by the LWRCL Native transport (use Zenoh)");
    }

    // Records a service or client of the parent (owner) node in the process graph, returns it.
    template <class T, class Endpoint>
    std::shared_ptr<Endpoint> lwrcl_registered_endpoint(core::EndpointKind kind, const std::string &name,
                                                        std::shared_ptr<Endpoint> endpoint)
    {
      auto &owner = lwrcl_entity_owner();
      endpoint->bind_transport(owner.transport_, &lwrcl::ok);
      owner.record_endpoint<T>(kind, name, endpoint);
      return endpoint;
    }
    native::rpc::CallbackOptions lwrcl_rpc_options(CallbackGroup::SharedPtr group)
    {
      auto &owner = lwrcl_entity_owner();
      if (group && !owner.lwrcl_has_callback_group(group))
        throw std::invalid_argument("Callback group does not belong to this node");
      group = owner.lwrcl_entity_group(group);
      return {group, group ? group->lwrcl_callback_mutex() : owner.callback_mutex_};
    }

    template <class T, class Callback, class... Args>
    auto create_service(const std::string &name, Callback &&cb, Args &&...args)
    {
      using Request = typename T::Request;
      using Response = typename T::Response;
      using Fn = std::decay_t<Callback>;
      auto &owner = lwrcl_entity_owner();
      const auto resolved = resolve(name, true);
      const auto options = lwrcl_rpc_options(::lwrcl::detail::group_of(args...));
      if constexpr (std::is_invocable_v<Fn &, std::shared_ptr<Request>, std::shared_ptr<Response>>)
      {
        return lwrcl_registered_endpoint<T>(core::EndpointKind::Service, resolved,
            owner.transport_->create_service<T>(resolved, std::forward<Callback>(cb), options));
      }
      else if constexpr (std::is_invocable_v<Fn &, std::shared_ptr<rmw_request_id_t>, std::shared_ptr<Request>>)
      {
        // rclcpp's deferred-response form: the response goes out with Service::send_response().
        return lwrcl_registered_endpoint<T>(core::EndpointKind::Service, resolved,
            owner.transport_->create_deferred_service<T>(resolved,
            [fn = Fn(std::forward<Callback>(cb))](int64_t id, std::shared_ptr<Request> request) mutable {
              auto header = std::make_shared<rmw_request_id_t>();
              std::memset(header->writer_guid, 0, sizeof(header->writer_guid));
              header->sequence_number = id;
              fn(std::move(header), std::move(request));
            }, options));
      }
      else
      {
        // rclcpp also accepts (const std::shared_ptr<rmw_request_id_t>, request, response).
        static_assert(std::is_invocable_v<Fn &, std::shared_ptr<rmw_request_id_t>, std::shared_ptr<Request>,
                                          std::shared_ptr<Response>>,
                      "Unsupported service callback signature");
        return lwrcl_registered_endpoint<T>(core::EndpointKind::Service, resolved,
            owner.transport_->create_service<T>(resolved,
            [fn = Fn(std::forward<Callback>(cb))](std::shared_ptr<Request> request,
                                                  std::shared_ptr<Response> response) mutable {
              fn(std::make_shared<rmw_request_id_t>(), std::move(request), std::move(response));
            }, options));
      }
    }

    template <class T, class... Args>
    auto create_client(const std::string &name, Args &&...args)
    {
      const auto resolved = resolve(name, true);
      const auto options = lwrcl_rpc_options(::lwrcl::detail::group_of(args...));
      return lwrcl_registered_endpoint<T>(core::EndpointKind::Client, resolved,
          lwrcl_entity_owner().transport_->create_client<T>(resolved, options));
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
#include "core/node_interfaces_methods.inc"
    std::atomic<bool> closed_{false};
    void stop_spin();
    bool try_spin_some();
    bool try_spin_one();
    // Blocks up to timeout (no busy wait) until this node may have work: a message, a due timer,
    // a wakeup (stop_spin(), a new timer), shutdown. Used by the executors' spin_once().
    void wait_for_work(std::chrono::nanoseconds timeout);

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
    std::shared_ptr<std::mutex> callback_mutex_;
    Clock::SharedPtr clock_;
    std::string name_;
    std::string namespace_;
    std::string fully_qualified_name_ = core::fully_qualified_node_name(namespace_, name_);
    // Built once: get_logger() is called per log line and must not build strings or lock.
    Logger logger_{detail::node_logger_name(namespace_, name_)};
    NodeOptions node_options_;
    std::atomic<bool> stop_flag_{false};
    std::atomic<size_t> next_entity_{0};
    std::atomic<uint64_t> entity_generation_{0};
    core::EntityList<ITimerBase> timer_list_;
    mutable std::mutex timer_list_mutex_;
    mutable std::mutex parameters_mutex_;
    Parameters parameters_;

  };
#include "core/executors.inc"
#include "core/spin_future.inc"
} // namespace lwrcl

#include "core/node_interfaces.hpp"
