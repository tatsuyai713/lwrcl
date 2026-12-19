#ifndef LWRCL_HPP_
#define LWRCL_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <forward_list>
#include <cstdio>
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

// Nodes on Native IPC graphs (NodeOptions::context() with an enclave, see rclcpp/context.hpp) need
// the Native transport: Linux and the CycloneDDS-generated message types.
#if !defined(LWRCL_HAS_NATIVE_GRAPHS) && !defined(LWRCL_NO_NATIVE_GRAPHS) && defined(__linux__) && \
    defined(__has_include)
#if __has_include(<dds/topic/TopicTraits.hpp>)
#define LWRCL_HAS_NATIVE_GRAPHS 1
#endif
#endif

#include "core/node_topics.hpp"
#include "core/node_interfaces_fwd.hpp"
#include "core/node_entities.hpp"
#include "clock_time_duration.hpp"
#include "logger.hpp"
#include "parameter.hpp"
#include "core/parameter_types.hpp"
#include "core/graph.hpp"
#include "publisher.hpp"
#include "qos.hpp"
#include "rate.hpp"
#include "serialized_message.hpp"
#include "subscription.hpp"
#include "timer.hpp"
#include "zenoh_header.hpp"
#include "core/client_requests.hpp"

namespace lwrcl
{
  extern void lwrcl_signal_handler(int signal);
  class Node;
  class IService;
  template <typename T>
  class Service;
  class IClient;
  template <typename T>
  class Client;

  // rclcpp::GenericPublisher / GenericSubscription (see generic_endpoints.inc).
#define LWRCL_HAS_GENERIC_TOPICS 1
  using GenericPublisher = Publisher<SerializedMessage>;
  using GenericSubscription = Subscription<SerializedMessage>;

  bool ok(void);
  void spin(std::shared_ptr<lwrcl::Node> node);
  void init(int argc, char *argv[]);
  void shutdown(void);
  void stop_spin(void);
  void sleep_for(const lwrcl::Duration &duration);
  void spin_some(std::shared_ptr<lwrcl::Node> node);

  class Node : public std::enable_shared_from_this<Node>,
               public core::MiddlewareTopics<Node, Publisher, Subscription>,
               public core::NodeEntities<Node, Service, Client>
  {
  public:
    using SharedPtr = std::shared_ptr<Node>;

#include "core/node_options.inc"

    std::shared_ptr<ZenohParticipant> get_participant() const;

    // A node whose context names a Native IPC graph (see rclcpp/context.hpp): its Native graph,
    // else nullptr. Its subscriptions take the callback as given (no adapter, no copy of a const
    // sample) and its Native dispatch runs them.
    detail::NativeGraph *lwrcl_native_graph() const { return native_graph_.get(); }
    template <typename T, typename Callback>
    std::shared_ptr<Subscription<T>> lwrcl_native_subscription(const std::string &topic, const QoS &qos,
                                                              Callback &&callback,
                                                              const std::shared_ptr<CallbackGroup> &group_option)
    {
      const std::string resolved = resolve_topic_name(topic);
#ifdef LWRCL_HAS_NATIVE_GRAPHS
      if constexpr (detail::native_graph_type<T>)
      {
        auto &node = ::lwrcl::detail::entity_owner(*this);  // the parent of a sub-node
        auto group = node.lwrcl_entity_group(group_option);
        auto subscription = std::make_shared<Subscription<T>>(
            detail::make_native_subscription<T>(*node.native_graph_, resolved, qos, std::forward<Callback>(callback),
                                                group, group ? group->lwrcl_callback_mutex() : node.callback_mutex_),
            resolved);
        core::detail::register_local_endpoint<T>(node, false, resolved, subscription);
        {
          std::lock_guard<std::mutex> lock(node.entity_list_mutex_);
          node.subscription_list_.push_front(subscription);
          node.entity_generation_.fetch_add(1, std::memory_order_acq_rel);
        }
        node.notify_spin_wakeup();
        return subscription;
      }
#endif
      (void)qos;
      (void)callback;
      (void)group_option;
      throw_native_unsupported(resolved);
    }
    // As rclcpp: C strings that stay valid for the life of the node.
    const char *get_name() const;
    const char *get_namespace() const;
    const char *get_fully_qualified_name() const;
    Logger get_logger() const;
    const NodeOptions &get_node_options() const;

  private:
    friend class core::NodeTopics<Node, Publisher, Subscription>;

    template <typename T>
    std::shared_ptr<Publisher<T>> make_transport_publisher(
        const std::string &full_topic, const QoS &qos)
    {
      if (native_graph_)
      {
#ifdef LWRCL_HAS_NATIVE_GRAPHS
        if constexpr (detail::native_graph_type<T>)
          return std::make_shared<Publisher<T>>(detail::make_native_publisher<T>(*native_graph_, full_topic, qos),
                                                full_topic);
#endif
        throw_native_unsupported(full_topic);
      }
      auto publisher = std::make_shared<Publisher<T>>(
          participant_, full_topic, qos, node_id_, namespace_, name_);
      return publisher;
    }

    template <typename T>
    std::shared_ptr<Subscription<T>> make_transport_subscription(
        const std::string &full_topic, const QoS &qos,
        std::function<void(std::shared_ptr<T>)> callback_function)
    {
      if (native_graph_)
      {
#ifdef LWRCL_HAS_NATIVE_GRAPHS
        if constexpr (detail::native_graph_type<T>)
          return std::make_shared<Subscription<T>>(
              detail::make_native_subscription<T>(*native_graph_, full_topic, qos, std::move(callback_function),
                                                  nullptr, callback_mutex_),
              full_topic);
#endif
        throw_native_unsupported(full_topic);
      }
      auto subscription = std::make_shared<Subscription<T>>(
          participant_, full_topic, qos, std::move(callback_function),
          callback_mutex_, node_id_, namespace_, name_);
      subscription->attach_to_node(node_cv_, node_cv_mutex_, node_data_pending_);
      return subscription;
    }

    friend class core::NodeEntities<Node, Service, Client>;

    [[noreturn]] void throw_native_unsupported(const std::string &name) const;

    template <typename T>
    std::shared_ptr<Service<T>> make_transport_service(const std::string &resolved,
        std::function<void(std::shared_ptr<typename T::Request>, std::shared_ptr<typename T::Response>)> callback_function)
    {
      if (native_graph_) throw_native_unsupported(resolved);
      return std::make_shared<Service<T>>(
          participant_, resolved, std::move(callback_function),
          callback_mutex_, node_id_, namespace_, name_);
    }

    // Deferred-response service (rclcpp's (request_header, request) callback + send_response()).
    template <typename T>
    std::shared_ptr<Service<T>> make_transport_service(const std::string &resolved,
        std::function<void(std::shared_ptr<rmw_request_id_t>, std::shared_ptr<typename T::Request>)> callback_function)
    {
      if (native_graph_) throw_native_unsupported(resolved);
      return std::make_shared<Service<T>>(
          participant_, resolved, std::move(callback_function),
          callback_mutex_, node_id_, namespace_, name_);
    }

    template <typename T>
    std::shared_ptr<Client<T>> make_transport_client(const std::string &resolved)
    {
      if (native_graph_) throw_native_unsupported(resolved);
      return std::make_shared<Client<T>>(
          participant_, resolved, callback_mutex_, node_id_, namespace_, name_);
    }

  public:
    static std::shared_ptr<Node> make_shared(int domain_id);
    static std::shared_ptr<Node> make_shared(int domain_id, const std::string &name);
    static std::shared_ptr<Node> make_shared(int domain_id, const std::string &name, const std::string &ns);
    static std::shared_ptr<Node> make_shared(int domain_id, const std::string &name, const std::string &ns, const NodeOptions &options);
    static std::shared_ptr<Node> make_shared(const std::string &name);
    static std::shared_ptr<Node> make_shared(const std::string &name, const NodeOptions &options)
    {
      return make_shared(name, "", options);
    }
    static std::shared_ptr<Node> make_shared(const std::string &name, const std::string &ns);
    static std::shared_ptr<Node> make_shared(const std::string &name, const std::string &ns, const NodeOptions &options);
    static std::shared_ptr<Node> make_shared(std::shared_ptr<ZenohParticipant> participant);
    static std::shared_ptr<Node> make_shared(std::shared_ptr<ZenohParticipant> participant, const std::string &name);
    static std::shared_ptr<Node> make_shared(std::shared_ptr<ZenohParticipant> participant, const std::string &name, const std::string &ns);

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
    explicit Node(std::shared_ptr<ZenohParticipant> participant);
    Node(std::shared_ptr<ZenohParticipant> participant, const std::string &name);
    Node(std::shared_ptr<ZenohParticipant> participant, const std::string &name, const std::string &ns);

    virtual ~Node();
    Node(const Node &) = delete;
    Node &operator=(const Node &) = delete;
    Node(Node &&) = delete;
    Node &operator=(Node &&) = delete;

#include "core/parameters.inc"
#include "core/node_interfaces_methods.inc"
#include "generic_endpoints.inc"

    // Graph queries over the domain's liveliness tokens (all processes, as rmw_zenoh_cpp).
    size_t count_publishers(const std::string &topic_name) const
    {
      return count_graph_entities("MP", resolve_topic_name(topic_name));
    }
    size_t count_subscribers(const std::string &topic_name) const
    {
      return count_graph_entities("MS", resolve_topic_name(topic_name));
    }
    size_t count_services(const std::string &service_name) const
    {
      return count_graph_entities("SS", resolve_service_name(service_name));
    }
    size_t count_clients(const std::string &service_name) const
    {
      return count_graph_entities("SC", resolve_service_name(service_name));
    }
    std::map<std::string, std::vector<std::string>> get_topic_names_and_types() const;
    std::map<std::string, std::vector<std::string>> get_service_names_and_types() const;
    std::vector<std::string> get_node_names() const;

    std::atomic<bool> closed_{false};
    void stop_spin();
    bool try_spin_some();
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
    void init_zenoh_session(size_t domain_id);
    void notify_spin_wakeup();
    size_t count_graph_entities(const char *kind, const std::string &name) const;

    std::shared_ptr<ZenohParticipant> participant_;
    std::shared_ptr<detail::NativeGraph> native_graph_;  // set: the node is on a Native IPC graph
    std::optional<zenoh::LivelinessToken> node_lv_token_;
    uint32_t node_id_{0};
    std::shared_ptr<std::mutex> callback_mutex_;
    std::shared_ptr<std::condition_variable> node_cv_;
    std::shared_ptr<std::mutex> node_cv_mutex_;
    std::shared_ptr<std::atomic<bool>> node_data_pending_;
    uint64_t wake_count_{0}; // guarded by *node_cv_mutex_; bumped by notify_spin_wakeup()
    Clock::SharedPtr clock_;
    std::string name_;
    std::string namespace_;
    std::string fully_qualified_name_ = core::fully_qualified_node_name(namespace_, name_);
    // Built once: get_logger() is called per log line and must not build strings or lock.
    Logger logger_{detail::node_logger_name(namespace_, name_)};
    core::LocalGraphNode graph_node_{fully_qualified_name_};
    NodeOptions node_options_;
    std::atomic<bool> stop_flag_{false};
    bool participant_owned_{true};

    mutable std::mutex entity_list_mutex_;

    // Bumped whenever a subscription or timer is added so spin() only re-snapshots the entity lists when they change.

    std::atomic<uint64_t> entity_generation_{0};
    std::forward_list<std::shared_ptr<IPublisher>> publisher_list_;
    std::forward_list<std::shared_ptr<ISubscription>> subscription_list_;
    std::forward_list<std::shared_ptr<ITimerBase>> timer_list_;
    mutable std::mutex timer_list_mutex_;
    std::forward_list<std::shared_ptr<IService>> service_list_;
    std::forward_list<std::shared_ptr<IClient>> client_list_;
    mutable std::mutex parameters_mutex_;
    Parameters parameters_;

    // As rclcpp: validated, expanded ("~/x", "{node}", relative names, sub-namespace) and remapped.
    std::string resolve_topic_name(const std::string &topic) const { return lwrcl_resolve_name(topic, false); }

    std::string resolve_service_name(const std::string &service_name) const
    {
      return lwrcl_resolve_name(service_name, true);
    }
  };

#include "core/future.inc"
#include "core/executors.inc"

  class IService
  {
  public:

    using SharedPtr = std::shared_ptr<IService>;
    virtual ~IService() = default;
    virtual void stop() = 0;

    IService(const IService &) = delete;
    IService &operator=(const IService &) = delete;
    IService(IService &&) = default;
    IService &operator=(IService &&) = default;

  protected:
    IService() = default;
  };

  template <typename T>
  class Service : public IService, public std::enable_shared_from_this<Service<T>>
  {
  public:
    using SharedPtr = std::shared_ptr<Service>;
    using SharedRequest = std::shared_ptr<typename T::Request>;
    using SharedResponse = std::shared_ptr<typename T::Response>;

    Service(
        std::shared_ptr<ZenohParticipant> participant,
        const std::string &service_name,
        std::function<void(SharedRequest, SharedResponse)> callback_function,
        std::shared_ptr<std::mutex> node_mutex,
        size_t node_id = 0,
        const std::string &node_namespace = "/",
        const std::string &node_name = "lwrcl_node",
        std::function<void(std::shared_ptr<rmw_request_id_t>, SharedRequest)> deferred_callback = nullptr)
        : IService(),
          std::enable_shared_from_this<Service<T>>(),
          participant_(std::move(participant)),
          service_name_(service_name),
          entity_id_(participant_ ? participant_->next_entity_id() : 0),
          state_(std::make_shared<State>())
    {
      if (!participant_)
      {
        throw std::invalid_argument("ZenohParticipant pointer must not be null");
      }
      state_->callback = std::move(callback_function);
      state_->deferred_callback = std::move(deferred_callback);
      state_->node_mutex = std::move(node_mutex);

      const std::string dds_srv_type = zenoh_compat::get_dds_service_type_name<typename T::Request>();
      const std::string type_hash =
          zenoh_compat::get_service_type_hash<typename T::Request, typename T::Response>();
      const size_t domain_id = participant_->domain_id();
      const std::string q_key = zenoh_compat::make_topic_sub_keyexpr(
          domain_id, service_name_, dds_srv_type);

      try
      {
        // Requests are handed to a worker thread: user callbacks must not run
        // on (and block) the Zenoh network thread shared by the whole process.
        state_->worker = std::thread([st = state_]() { worker_loop(st); });

        auto st = state_;
        // complete = true, as rmw_zenoh_cpp declares its services: its clients query with
        // Z_QUERY_TARGET_ALL_COMPLETE, which no router forwards to an incomplete queryable
        // (ros2 service call / rclcpp clients then wait forever).
        zenoh::Session::QueryableOptions queryable_opts;
        queryable_opts.complete = true;
        queryable_.emplace(participant_->session().declare_queryable(
            zenoh::KeyExpr(q_key),
            [st](const zenoh::Query &query) {
              std::lock_guard<std::mutex> lock(st->mtx);
              if (!st->alive) return;
              st->pending.push_back(query.clone());
              st->cv.notify_one();
            },
            zenoh::closures::none, std::move(queryable_opts)));

        const std::string lv_key = zenoh_compat::make_liveliness_keyexpr(
            domain_id,
            participant_->zid_str(),
            node_id,
            entity_id_,
            "SS",
            node_namespace,
            node_name,
            service_name_,
            dds_srv_type,
            type_hash,
            zenoh_compat::qos_to_keyexpr(QoS(10)));
        lv_token_.emplace(participant_->session().liveliness_declare_token(
            zenoh::KeyExpr(lv_key)));
      }
      catch (const std::exception &e)
      {
        stop();
        throw std::runtime_error("Failed to create Zenoh service: " + std::string(e.what()));
      }
    }

    // rclcpp's deferred-response form: the callback gets (request_header, request) and the
    // response is sent later with send_response(*request_header, response), from any thread.
    Service(
        std::shared_ptr<ZenohParticipant> participant,
        const std::string &service_name,
        std::function<void(std::shared_ptr<rmw_request_id_t>, SharedRequest)> deferred_callback,
        std::shared_ptr<std::mutex> node_mutex,
        size_t node_id = 0,
        const std::string &node_namespace = "/",
        const std::string &node_name = "lwrcl_node")
        : Service(std::move(participant), service_name, std::function<void(SharedRequest, SharedResponse)>(),
                  std::move(node_mutex), node_id, node_namespace, node_name, std::move(deferred_callback))
    {
    }

    ~Service() override { stop(); }

    const char *get_service_name() const { return service_name_.c_str(); }

    // Replies to a request taken by a deferred-response callback. Throws if the header is not one
    // of this service's pending requests (as rclcpp does for an invalid request id).
    void send_response(rmw_request_id_t &request_header, typename T::Response &response)
    {
      std::optional<zenoh::Query> query;
      {
        std::lock_guard<std::mutex> lock(state_->mtx);
        auto it = state_->deferred.find(request_header.sequence_number);
        if (it == state_->deferred.end())
        {
          throw std::runtime_error("send_response: unknown request id for service " + service_name_);
        }
        query.emplace(std::move(it->second));
        state_->deferred.erase(it);
      }
      reply(*query, response);
    }

    Service(const Service &) = delete;
    Service &operator=(const Service &) = delete;
    Service(Service &&) = delete;
    Service &operator=(Service &&) = delete;

    void stop() override
    {
      zenoh_compat::release(lv_token_);
      zenoh_compat::release(queryable_);
      {
        std::lock_guard<std::mutex> lock(state_->mtx);
        state_->alive = false;
        state_->cv.notify_all();
      }
      if (state_->worker.joinable())
      {
        if (state_->worker.get_id() == std::this_thread::get_id())
        {
          state_->worker.detach();
        }
        else
        {
          state_->worker.join();
        }
      }
      std::lock_guard<std::mutex> lock(state_->mtx);
      state_->pending.clear();
      state_->deferred.clear();
    }

  private:
    struct State
    {
      std::mutex mtx;
      std::condition_variable cv;
      std::deque<zenoh::Query> pending;
      bool alive = true;
      std::thread worker;
      std::function<void(SharedRequest, SharedResponse)> callback;
      std::shared_ptr<std::mutex> node_mutex;
      // Deferred-response mode: requests waiting for send_response(), by local request id.
      std::function<void(std::shared_ptr<rmw_request_id_t>, SharedRequest)> deferred_callback;
      std::unordered_map<int64_t, zenoh::Query> deferred;
      int64_t next_request_id = 1;
    };

    static void worker_loop(const std::shared_ptr<State> &st)
    {
      while (true)
      {
        std::optional<zenoh::Query> query;
        {
          std::unique_lock<std::mutex> lock(st->mtx);
          st->cv.wait(lock, [&st]() { return !st->alive || !st->pending.empty(); });
          if (!st->alive) return;
          query.emplace(std::move(st->pending.front()));
          st->pending.pop_front();
        }
        handle_query(*st, *query);
      }
    }

    static void handle_query(State &st, const zenoh::Query &query)
    {
      try
      {
        auto payload_opt = query.get_payload();
        if (!payload_opt) return;
        const std::vector<uint8_t> payload = payload_opt->get().as_vector();
        if (payload.size() < 4) return;

        auto request = std::make_shared<typename T::Request>();
        Serialization<typename T::Request>::deserialize_from_buffer(payload.data(), payload.size(), request.get());

        if (st.deferred_callback)
        {
          auto header = std::make_shared<rmw_request_id_t>();
          std::memset(header->writer_guid, 0, sizeof(header->writer_guid));
          if (auto att_opt = query.get_attachment())
          {
            zenoh_compat::AttachmentData req_att(att_opt->get());
            const auto gid = req_att.source_gid();
            std::memcpy(header->writer_guid, gid.data(), std::min(gid.size(), sizeof(header->writer_guid)));
          }
          {
            std::lock_guard<std::mutex> lock(st.mtx);
            header->sequence_number = st.next_request_id++;
            st.deferred.emplace(header->sequence_number, query.clone());
          }
          std::unique_lock<std::mutex> lock;
          if (st.node_mutex) lock = std::unique_lock<std::mutex>(*st.node_mutex);
          st.deferred_callback(header, request);
          return;
        }

        auto response = std::make_shared<typename T::Response>();
        {
          std::unique_lock<std::mutex> lock;
          if (st.node_mutex) lock = std::unique_lock<std::mutex>(*st.node_mutex);
          if (!st.callback) return;
          st.callback(request, response);
        }
        reply(query, *response);
      }
      catch (const std::exception &e)
      {
        std::cerr << "Zenoh service request failed: " << e.what() << std::endl;
      }
      catch (...)
      {
        std::cerr << "Zenoh service request failed: unknown exception" << std::endl;
      }
    }

    static void reply(const zenoh::Query &query, const typename T::Response &response_ref)
    {
      try
      {
        const auto *response = &response_ref;
        std::vector<uint8_t> resp_buf = Serialization<typename T::Response>::serialize_to_vector(*response);

        zenoh::Query::ReplyOptions reply_opts;
        // Echo sequence_number + client GID: rmw_zenoh_cpp matches replies with them.
        if (auto att_opt = query.get_attachment())
        {
          zenoh_compat::AttachmentData req_att(att_opt->get());
          zenoh_compat::AttachmentData resp_att(
              req_att.sequence_number(), zenoh_compat::now_ns(), req_att.source_gid());
          reply_opts.attachment = resp_att.serialize_to_zbytes();
        }

        // Reply on the key the client asked for (it carries the client's type
        // hash; a reply key that does not intersect the query is rejected).
        query.reply(query.get_keyexpr(), zenoh::Bytes(std::move(resp_buf)), std::move(reply_opts));
      }
      catch (const std::exception &e)
      {
        std::cerr << "Zenoh service request failed: " << e.what() << std::endl;
      }
      catch (...)
      {
        std::cerr << "Zenoh service request failed: unknown exception" << std::endl;
      }
    }

    std::shared_ptr<ZenohParticipant> participant_;
    std::string service_name_;
    uint32_t entity_id_;
    std::shared_ptr<State> state_;
    std::optional<zenoh::Queryable<void>> queryable_;
    std::optional<zenoh::LivelinessToken> lv_token_;
  };

  class IClient
  {
  public:

    using SharedPtr = std::shared_ptr<IClient>;
    virtual ~IClient() = default;
    virtual void stop() = 0;

    IClient(const IClient &) = delete;
    IClient &operator=(const IClient &) = delete;
    IClient(IClient &&) = default;
    IClient &operator=(IClient &&) = default;

  protected:
    IClient() = default;
  };

  template <typename T>
  class Client : public IClient, public std::enable_shared_from_this<Client<T>>
  {
  public:
    using SharedPtr = std::shared_ptr<Client>;
    using SharedRequest = std::shared_ptr<typename T::Request>;
    using SharedResponse = std::shared_ptr<typename T::Response>;

    Client(
        std::shared_ptr<ZenohParticipant> participant,
        const std::string &service_name,
        std::shared_ptr<std::mutex> /*node_mutex*/,
        size_t node_id = 0,
        const std::string &node_namespace = "/",
        const std::string &node_name = "lwrcl_node")
        : IClient(),
          std::enable_shared_from_this<Client<T>>(),
          participant_(std::move(participant)),
          service_name_(service_name),
          entity_id_(participant_ ? participant_->next_entity_id() : 0),
          state_(std::make_shared<CallbackState>())
    {
      if (!participant_)
      {
        throw std::invalid_argument("ZenohParticipant pointer must not be null");
      }

      const std::string dds_srv_type = zenoh_compat::get_dds_service_type_name<typename T::Request>();
      const std::string type_hash =
          zenoh_compat::get_service_type_hash<typename T::Request, typename T::Response>();
      const size_t domain_id = participant_->domain_id();
      gid_ = zenoh_compat::make_entity_gid(participant_->zid(), entity_id_);
      srv_key_ = zenoh_compat::make_topic_keyexpr(domain_id, service_name_, dds_srv_type, type_hash);

      try
      {
        const std::string lv_key = zenoh_compat::make_liveliness_keyexpr(
            domain_id,
            participant_->zid_str(),
            node_id,
            entity_id_,
            "SC",
            node_namespace,
            node_name,
            service_name_,
            dds_srv_type,
            type_hash,
            zenoh_compat::qos_to_keyexpr(QoS(10)));
        lv_token_.emplace(participant_->session().liveliness_declare_token(
            zenoh::KeyExpr(lv_key)));

        const std::string srv_pattern =
            "@ros2_lv/" + std::to_string(domain_id) + "/*/*/*/SS/*/*/*/" +
            zenoh_compat::mangle_name(zenoh_compat::normalize_fq_name(service_name_)) + "/**";
        srv_counter_ = std::make_unique<zenoh_compat::LivelinessCounter>(
            participant_->session(), srv_pattern);
      }
      catch (const std::exception &e)
      {
        stop();
        throw std::runtime_error("Failed to create Zenoh client: " + std::string(e.what()));
      }
    }

    ~Client() override { stop(); }

    Client(const Client &) = delete;
    Client &operator=(const Client &) = delete;
    Client(Client &&) = delete;
    Client &operator=(Client &&) = delete;

    void stop() override
    {
      state_->alive.store(false, std::memory_order_release);
      zenoh_compat::release(srv_counter_);
      zenoh_compat::release(lv_token_);
    }

    // async_send_request(request[, callback]) as rclcpp (FutureAndRequestId, ...), and
    // remove_pending_request / prune_pending_requests / prune_requests_older_than. A callback runs
    // on the Zenoh reply thread, not inside the node's executor, so it is not serialized with the
    // node's other callbacks.
    LWRCL_CLIENT_REQUEST_API(typename T::Response)

    const char *get_service_name() const { return service_name_.c_str(); }

  private:
    using PendingComplete = typename ::lwrcl::detail::PendingRequests<typename T::Response>::Complete;

    static std::exception_ptr client_error(const std::string &what)
    {
      return std::make_exception_ptr(std::runtime_error(what));
    }

    // Sends the request; returns its id (the rmw_zenoh sequence number). The result (or the
    // error) goes to `complete`, unless the request was removed from the pending table before.
    int64_t send_request_impl(SharedRequest request, PendingComplete complete)
    {
      const int64_t seq = seq_.fetch_add(1, std::memory_order_relaxed);
      auto pending = pending_requests_;
      pending->add(seq, std::move(complete));
      if (!request)
      {
        pending->complete(seq, nullptr, client_error("Request pointer is null"));
        return seq;
      }
      if (!state_->alive.load(std::memory_order_acquire) || !participant_)
      {
        pending->complete(seq, nullptr, client_error("Zenoh client is stopped"));
        return seq;
      }

      std::vector<uint8_t> req_buf;
      try
      {
        req_buf = Serialization<typename T::Request>::serialize_to_vector(*request);
      }
      catch (const std::exception &e)
      {
        pending->complete(seq, nullptr, client_error(std::string("Failed to serialize request: ") + e.what()));
        return seq;
      }

      zenoh_compat::AttachmentData att(seq, zenoh_compat::now_ns(), gid_);

      zenoh::Session::GetOptions get_opts;
      get_opts.payload = zenoh::Bytes(std::move(req_buf));
      get_opts.attachment = att.serialize_to_zbytes();
      get_opts.target = Z_QUERY_TARGET_ALL;
      get_opts.consolidation = zenoh::ConsolidationMode::Z_CONSOLIDATION_MODE_NONE;

      auto st = state_;
      try
      {
        participant_->session().get(
            zenoh::KeyExpr(srv_key_),
            "",
            [pending, seq, st](const zenoh::Reply &reply) {
              if (!st->alive.load(std::memory_order_acquire)) return;
              if (!reply.is_ok()) return;
              try
              {
                const std::vector<uint8_t> resp_bytes = reply.get_ok().get_payload().as_vector();
                if (resp_bytes.size() < 4)
                {
                  pending->complete(seq, nullptr, client_error("Zenoh service response payload too short"));
                  return;
                }
                auto resp = std::make_shared<typename T::Response>();
                Serialization<typename T::Response>::deserialize_from_buffer(
                    resp_bytes.data(), resp_bytes.size(), resp.get());
                pending->complete(seq, std::move(resp));
              }
              catch (const std::exception &e)
              {
                pending->complete(seq, nullptr, client_error(std::string("Zenoh response error: ") + e.what()));
              }
            },
            [pending, seq]() {
              // No-op when a reply completed (or the request was removed) before.
              pending->complete(seq, nullptr, client_error("Zenoh service query closed without reply"));
            },
            std::move(get_opts));
      }
      catch (const std::exception &e)
      {
        pending->complete(seq, nullptr, client_error(e.what()));
      }
      return seq;
    }

  public:

    template <typename DurationT = std::chrono::nanoseconds>
    bool wait_for_service(const DurationT &timeout = std::chrono::nanoseconds(-1))
    {
      const auto timeout_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(timeout);
      const bool infinite = timeout_ns.count() < 0;
      const auto end_time = infinite
                                ? std::chrono::steady_clock::time_point::max()
                                : (std::chrono::steady_clock::now() + timeout_ns);
      while (ok() && state_->alive.load(std::memory_order_acquire))
      {
        if (service_is_ready()) return true;
        if (!infinite && std::chrono::steady_clock::now() >= end_time) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      return service_is_ready();
    }

    bool service_is_ready() const
    {
      return state_->alive.load(std::memory_order_acquire) && srv_counter_ && srv_counter_->count() > 0;
    }

  private:
    struct CallbackState
    {
      std::atomic<bool> alive{true};
    };

    static void set_promise_exception(
        const std::shared_ptr<std::promise<SharedResponse>> &promise, const std::string &msg)
    {
      if (!promise) return;
      try { promise->set_exception(std::make_exception_ptr(std::runtime_error(msg))); }
      catch (...) {}
    }

    std::shared_ptr<ZenohParticipant> participant_;
    std::string service_name_;
    uint32_t entity_id_;
    std::array<uint8_t, zenoh_compat::RMW_GID_SIZE> gid_{};
    std::string srv_key_;
    mutable std::atomic<int64_t> seq_{1};
    std::shared_ptr<CallbackState> state_;
    std::optional<zenoh::LivelinessToken> lv_token_;
    std::unique_ptr<zenoh_compat::LivelinessCounter> srv_counter_;
  };

#include "core/spin_future.inc"

#include "core/cdr_serialization.inc"
#include "core/serialized_passthrough.inc"
} // namespace lwrcl

#include "core/node_interfaces.hpp"

#define LWRCL_DEBUG(logger, ...) (logger).log(lwrcl::DEBUG, __VA_ARGS__)
#define LWRCL_INFO(logger, ...) (logger).log(lwrcl::INFO, __VA_ARGS__)
#define LWRCL_WARN(logger, ...) (logger).log(lwrcl::WARN, __VA_ARGS__)
#define LWRCL_ERROR(logger, ...) (logger).log(lwrcl::ERROR, __VA_ARGS__)

#ifdef LWRCL_HAS_NATIVE_GRAPHS
#include "transport/native_graph_bridge.hpp"
#endif

#endif // LWRCL_HPP_
