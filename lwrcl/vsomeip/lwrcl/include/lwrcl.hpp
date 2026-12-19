#ifndef LWRCL_HPP_
#define LWRCL_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <forward_list>
#include <functional>
#include <future>
#include <iostream>
#include <memory>
#include <mutex>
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
#include <vsomeip/vsomeip.hpp>

#include "core/node_topics.hpp"
#include "core/node_entities.hpp"
#include "clock_time_duration.hpp"
#include "logger.hpp"
#include "parameter.hpp"
#include "core/middleware_node.hpp"
#include <unordered_map>
#include "publisher.hpp"
#include "qos.hpp"
#include "rate.hpp"
#include "serialized_message.hpp"
#include "subscription.hpp"
#include "timer.hpp"
#include "vsomeip_header.hpp"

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

    SharedPtr get_node_base_interface() { return shared_from_this(); }

#include "core/node_options.inc"

    std::shared_ptr<vsomeip::application> get_participant() const;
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
      auto publisher = std::make_shared<Publisher<T>>(app_, full_topic, qos);
      return publisher;
    }

    template <typename T>
    std::shared_ptr<Subscription<T>> make_transport_subscription(
        const std::string &full_topic, const QoS &qos,
        std::function<void(std::shared_ptr<T>)> callback_function)
    {
      auto subscription = std::make_shared<Subscription<T>>(
          app_, full_topic, qos, std::move(callback_function), callback_mutex_);
      subscription->add_to_waitset(node_cv_, node_cv_mutex_, node_data_pending_);
      return subscription;
    }

    friend class core::NodeEntities<Node, Service, Client>;

    template <typename T, typename Callback>
    std::shared_ptr<Service<T>> make_transport_service(const std::string &resolved, Callback callback_function)
    {
      return std::make_shared<Service<T>>(
          app_, resolved, std::move(callback_function), callback_mutex_);
    }

    template <typename T>
    std::shared_ptr<Client<T>> make_transport_client(const std::string &resolved)
    {
      return std::make_shared<Client<T>>(app_, resolved, callback_mutex_);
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
    static std::shared_ptr<Node> make_shared(std::shared_ptr<vsomeip::application> participant);
    static std::shared_ptr<Node> make_shared(std::shared_ptr<vsomeip::application> participant, const std::string &name);
    static std::shared_ptr<Node> make_shared(std::shared_ptr<vsomeip::application> participant, const std::string &name, const std::string &ns);

    friend void lwrcl::spin(std::shared_ptr<Node> node);
    friend void lwrcl::spin_some(std::shared_ptr<Node> node);

    virtual void shutdown();
    virtual Clock::SharedPtr get_clock() const;
    Time now() const { return get_clock()->now(); }

    // Public ROS 2 compatible constructors
    explicit Node(int domain_id);
    Node(int domain_id, const std::string &name);
    Node(int domain_id, const std::string &name, const std::string &ns);
    Node(int domain_id, const std::string &name, const std::string &ns, const NodeOptions &options);
    explicit Node(const std::string &name);
    Node(const std::string &name, const std::string &ns);
    Node(const std::string &name, const std::string &ns, const NodeOptions &options);
    Node(const std::string &name, const NodeOptions &options) : Node(name, "", options) {}
    explicit Node(std::shared_ptr<vsomeip::application> participant);
    Node(std::shared_ptr<vsomeip::application> participant, const std::string &name);
    Node(std::shared_ptr<vsomeip::application> participant, const std::string &name, const std::string &ns);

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
    void init_vsomeip_app(const std::string &app_name);
    void notify_spin_wakeup();

    struct RegState
    {
      std::mutex mtx;
      std::condition_variable cv;
      std::atomic<bool> alive{true};
      std::atomic<bool> registered{false};
    };

    std::shared_ptr<vsomeip::application> app_;
    std::thread vsomeip_thread_;
    std::shared_ptr<std::mutex> callback_mutex_;
    std::shared_ptr<std::condition_variable> node_cv_;
    std::shared_ptr<std::mutex> node_cv_mutex_;
    std::shared_ptr<std::atomic<bool>> node_data_pending_;
    Clock::SharedPtr clock_;
    core::LocalGraphNode graph_node_;
    std::string name_;
    std::string namespace_;
    mutable std::once_flag fully_qualified_name_once_;
    mutable std::string fully_qualified_name_;
    NodeOptions node_options_;
    std::atomic<bool> stop_flag_{false};
    bool app_owned_{true};
    std::shared_ptr<RegState> reg_state_;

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

    std::string get_topic_prefix() const
    {
      if (namespace_.empty() || namespace_ == "/") return "rt/";
      std::string ns = namespace_;
      if (ns.front() == '/') ns = ns.substr(1);
      if (!ns.empty() && ns.back() != '/') ns += "/";
      return "rt/" + ns;
    }

    std::string resolve_topic_name(const std::string &topic) const
    {
      if (!topic.empty() && topic.front() == '/') return "rt" + topic;
      return get_topic_prefix() + topic;
    }

    std::string resolve_service_name(const std::string &service_name) const
    {
      if (!service_name.empty() && service_name.front() == '/') return service_name.substr(1);
      if (namespace_.empty() || namespace_ == "/") return service_name;
      std::string ns = namespace_;
      if (ns.front() == '/') ns = ns.substr(1);
      if (!ns.empty() && ns.back() != '/') ns += "/";
      return ns + service_name;
    }
  };

  namespace executors
  {
    class SingleThreadedExecutor : public Executor
    {
    public:
      SingleThreadedExecutor();
      ~SingleThreadedExecutor();

      SingleThreadedExecutor(const SingleThreadedExecutor &) = delete;
      SingleThreadedExecutor &operator=(const SingleThreadedExecutor &) = delete;
      SingleThreadedExecutor(SingleThreadedExecutor &&) = delete;
      SingleThreadedExecutor &operator=(SingleThreadedExecutor &&) = delete;

      void add_node(Node::SharedPtr node);
      void remove_node(Node::SharedPtr node);
      void spin();
      void spin_some();
      void clear();
      void cancel();

    private:
      std::vector<Node::SharedPtr> nodes_;
      std::atomic<bool> stop_flag_;
      std::atomic<bool> cancel_requested_{false};
      std::mutex mutex_;
    };

#if LWRCL_HAS_MULTI_EXECUTOR
    class MultiThreadedExecutor : public Executor
    {
    public:
      explicit MultiThreadedExecutor(size_t number_of_threads = 0);
      MultiThreadedExecutor(const ExecutorOptions &, size_t threads = 0)
          : MultiThreadedExecutor(threads) { (void)threads; }
      ~MultiThreadedExecutor() override;

      MultiThreadedExecutor(const MultiThreadedExecutor &) = delete;
      MultiThreadedExecutor &operator=(const MultiThreadedExecutor &) = delete;
      MultiThreadedExecutor(MultiThreadedExecutor &&) = delete;
      MultiThreadedExecutor &operator=(MultiThreadedExecutor &&) = delete;

      void add_node(Node::SharedPtr node);
      void remove_node(Node::SharedPtr node);
      void spin();
      void spin_some();
      void cancel();
      void clear();
      int get_number_of_threads() const;

    private:
      std::vector<Node::SharedPtr> nodes_;
      std::vector<std::thread> threads_;
      std::atomic<bool> stop_flag_;
      std::atomic<bool> cancel_requested_{false};
      size_t configured_threads_{0};
      std::atomic<size_t> active_threads_{0};
      mutable std::mutex mutex_;
    };
#endif
  } // namespace executors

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

    template <class Callback>
    Service(
        std::shared_ptr<vsomeip::application> app,
        const std::string &service_name,
        Callback callback_function,
        std::shared_ptr<std::mutex> node_mutex)
        : IService(),
          std::enable_shared_from_this<Service<T>>(),
          app_(std::move(app)),
          service_name_(service_name),
          node_mutex_(std::move(node_mutex)),
          service_id_(someip_id::topic_to_service_id(std::string("srv/") + service_name_)),
          instance_id_(someip_id::default_instance_id()),
          method_id_(someip_id::default_request_method_id()),
          state_(std::make_shared<CallbackState>())
    {
      if (!app_)
      {
        throw std::invalid_argument("vsomeip application pointer must not be null");
      }
      set_callback(std::move(callback_function));
      auto st = state_;
      app_->register_message_handler(
          service_id_, instance_id_, method_id_,
          [this, st](const std::shared_ptr<vsomeip::message> &message) {
            std::lock_guard<std::mutex> guard(st->cb_mutex);
            if (!st->alive.load(std::memory_order_acquire)) return;
            handle_request(message);
          });
      app_->offer_service(service_id_, instance_id_);
    }

    ~Service() override { stop(); }

    Service(const Service &) = delete;
    Service &operator=(const Service &) = delete;
    Service(Service &&) = delete;
    Service &operator=(Service &&) = delete;

    void stop() override
    {
      if (app_)
      {
        app_->unregister_message_handler(service_id_, instance_id_, method_id_);
        app_->stop_offer_service(service_id_, instance_id_);
      }
      std::lock_guard<std::mutex> guard(state_->cb_mutex);
      state_->alive.store(false, std::memory_order_release);
    }

    void send_response(const rmw_request_id_t &header, const typename T::Response &response)
    {
      std::shared_ptr<vsomeip::message> message;
      {
        std::lock_guard<std::mutex> lock(pending_mutex_);
        auto request = pending_.extract(header.sequence_number);
        if (!request || !state_->alive.load()) throw std::runtime_error("Unknown or completed service request");
        message = std::move(request.mapped());
      }
      reply(message, response);
    }

  private:
    using Immediate = std::function<void(SharedRequest, SharedResponse)>;
    using Deferred = std::function<void(std::shared_ptr<rmw_request_id_t>, SharedRequest)>;
    void set_callback(Immediate callback) { callback_function_ = std::move(callback); }
    void set_callback(Deferred callback) { deferred_ = std::move(callback); }

    void reply(const std::shared_ptr<vsomeip::message> &message, const typename T::Response &response)
    {
      if (!state_->alive.load(std::memory_order_acquire)) return;

      SerializedMessage serialized_response;
      Serialization<typename T::Response>::serialize_message(&response, &serialized_response);

      auto response_payload = vsomeip::runtime::get()->create_payload();
      const auto &raw = serialized_response.get_rcl_serialized_message();
      response_payload->set_data(
          reinterpret_cast<const vsomeip::byte_t *>(raw.buffer),
          static_cast<vsomeip::length_t>(raw.length));

      auto response_message = vsomeip::runtime::get()->create_response(message);
      response_message->set_payload(response_payload);
      app_->send(response_message);
    }

    struct CallbackState
    {
      std::mutex cb_mutex;
      std::atomic<bool> alive{true};
    };

    void handle_request(const std::shared_ptr<vsomeip::message> &message)
    {
      if (!message || !message->get_payload() || !app_ || (!callback_function_ && !deferred_)) return;
      if (message->get_message_type() != vsomeip::message_type_e::MT_REQUEST) return;

      try
      {
        auto payload = message->get_payload();
        SerializedMessage serialized_request;
        serialized_request.set_buffer(
            reinterpret_cast<char *>(const_cast<vsomeip::byte_t *>(payload->get_data())),
            payload->get_length());

        auto request = std::make_shared<typename T::Request>();
        Serialization<typename T::Request>::deserialize_message(&serialized_request, request.get());

        if (deferred_)
        {
          // Keep the original SOME/IP client and session for create_response().
          static std::atomic<int64_t> next{1};
          auto header = std::make_shared<rmw_request_id_t>();
          header->sequence_number = next.fetch_add(1, std::memory_order_relaxed);
          {
            std::lock_guard<std::mutex> lock(pending_mutex_);
            pending_.emplace(header->sequence_number, message);
          }
          std::unique_lock<std::mutex> lock;
          if (node_mutex_) lock = std::unique_lock<std::mutex>(*node_mutex_);
          deferred_(header, request);
          return;
        }

        auto response = std::make_shared<typename T::Response>();
        {
          std::unique_lock<std::mutex> lock;
          if (node_mutex_) lock = std::unique_lock<std::mutex>(*node_mutex_);
          callback_function_(request, response);
        }

        reply(message, *response);
      }
      catch (const std::exception &e)
      {
        std::cerr << "vsomeip service request handling error: " << e.what() << std::endl;
      }
      catch (...)
      {
        std::cerr << "vsomeip service unknown request handling error." << std::endl;
      }
    }

    std::shared_ptr<vsomeip::application> app_;
    std::string service_name_;
    Immediate callback_function_;
    Deferred deferred_;
    std::mutex pending_mutex_;
    std::map<int64_t, std::shared_ptr<vsomeip::message>> pending_;
    std::shared_ptr<std::mutex> node_mutex_;
    vsomeip::service_t service_id_;
    vsomeip::instance_t instance_id_;
    vsomeip::method_t method_id_;
    std::shared_ptr<CallbackState> state_;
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

  enum FutureReturnCode
  {
    SUCCESS,
    INTERRUPTED,
    TIMEOUT
  };

  class FutureBase
  {
  public:
    virtual ~FutureBase() = default;
    virtual std::future_status wait_for(std::chrono::milliseconds timeout) = 0;

    FutureBase(const FutureBase &) = delete;
    FutureBase &operator=(const FutureBase &) = delete;
    FutureBase(FutureBase &&) = default;
    FutureBase &operator=(FutureBase &&) = default;

  protected:
    FutureBase() = default;
  };

  template <typename T>
  class TypedFuture : public FutureBase
  {
  public:
    explicit TypedFuture(std::shared_future<std::shared_ptr<T>> future)
        : FutureBase(), future_(std::move(future)) {}

    TypedFuture(const TypedFuture &) = delete;
    TypedFuture &operator=(const TypedFuture &) = delete;
    TypedFuture(TypedFuture &&) = default;
    TypedFuture &operator=(TypedFuture &&) = default;

    std::future_status wait_for(std::chrono::milliseconds timeout) override
    {
      return future_.wait_for(timeout);
    }

    std::shared_ptr<T> get() { return future_.get(); }

  private:
    std::shared_future<std::shared_ptr<T>> future_;
  };

  template <typename T>
  class Client : public IClient, public std::enable_shared_from_this<Client<T>>
  {
  public:
    using SharedPtr = std::shared_ptr<Client>;
    using SharedRequest = std::shared_ptr<typename T::Request>;
    using SharedResponse = std::shared_ptr<typename T::Response>;
    using SharedFuture = std::shared_future<SharedResponse>;
    using PendingResponse = core::ResponsePromise<SharedResponse>;

    Client(
        std::shared_ptr<vsomeip::application> app,
        const std::string &service_name,
        std::shared_ptr<std::mutex> /*node_mutex*/)
        : IClient(),
          std::enable_shared_from_this<Client<T>>(),
          app_(std::move(app)),
          service_name_(service_name),
          service_id_(someip_id::topic_to_service_id(std::string("srv/") + service_name_)),
          instance_id_(someip_id::default_instance_id()),
          method_id_(someip_id::default_request_method_id()),
          service_available_(false),
          state_(std::make_shared<CallbackState>())
    {
      if (!app_)
      {
        throw std::invalid_argument("vsomeip application pointer must not be null");
      }
      auto st = state_;
      app_->register_message_handler(
          service_id_, instance_id_, method_id_,
          [this, st](const std::shared_ptr<vsomeip::message> &message) {
            std::lock_guard<std::mutex> guard(st->cb_mutex);
            if (!st->alive.load(std::memory_order_acquire)) return;
            handle_response(message);
          });
      app_->register_availability_handler(
          service_id_, instance_id_,
          [this, st](vsomeip::service_t, vsomeip::instance_t, bool is_available) {
            std::lock_guard<std::mutex> guard(st->cb_mutex);
            if (!st->alive.load(std::memory_order_acquire)) return;
            {
              std::lock_guard<std::mutex> lock(mutex_);
              service_available_.store(is_available, std::memory_order_release);
            }
            cv_.notify_all();
          });
      app_->request_service(service_id_, instance_id_);
    }

    ~Client() override { stop(); }

    Client(const Client &) = delete;
    Client &operator=(const Client &) = delete;
    Client(Client &&) = delete;
    Client &operator=(Client &&) = delete;

    void handle_response(const std::shared_ptr<vsomeip::message> &message)
    {
      if (!state_->alive.load(std::memory_order_acquire) || !message) return;
      if (message->get_message_type() != vsomeip::message_type_e::MT_RESPONSE &&
          message->get_message_type() != vsomeip::message_type_e::MT_ERROR)
      {
        return;
      }

      const vsomeip::session_t session_id = message->get_session();
      std::shared_ptr<PendingResponse> promise = pop_pending_by_session(session_id);
      if (!promise) return;

      if (!message->get_payload())
      {
        set_promise_exception(promise, "vsomeip service response payload is missing");
        return;
      }

      auto response = std::make_shared<typename T::Response>();
      try
      {
        auto payload = message->get_payload();
        SerializedMessage serialized;
        serialized.set_buffer(
            reinterpret_cast<char *>(const_cast<vsomeip::byte_t *>(payload->get_data())),
            payload->get_length());
        Serialization<typename T::Response>::deserialize_message(&serialized, response.get());
      }
      catch (const std::exception &e)
      {
        set_promise_exception(promise, std::string("vsomeip response deserialization failed: ") + e.what());
        return;
      }
      catch (...)
      {
        set_promise_exception(promise, "vsomeip response deserialization failed (unknown error)");
        return;
      }

      promise->set_value(std::move(response));
    }

    void stop() override
    {
      if (app_)
      {
        app_->unregister_message_handler(service_id_, instance_id_, method_id_);
        app_->unregister_availability_handler(service_id_, instance_id_);
        app_->release_service(service_id_, instance_id_);
      }
      {
        std::lock_guard<std::mutex> guard(state_->cb_mutex);
        state_->alive.store(false, std::memory_order_release);
      }
      fail_pending_requests("vsomeip client stopped before response was received");
      {
        std::lock_guard<std::mutex> lock(mutex_);
        service_available_.store(false, std::memory_order_release);
      }
      cv_.notify_all();
    }

    SharedFuture async_send_request(SharedRequest request, std::function<void(SharedFuture)> callback = {})
    {
      auto promise = std::make_shared<PendingResponse>(std::move(callback));
      auto future = promise->future();

      if (!request)
      {
        set_promise_exception(promise, "Request pointer is null");
        return future;
      }
      if (!state_->alive.load(std::memory_order_acquire))
      {
        set_promise_exception(promise, "vsomeip client is stopped");
        return future;
      }
      if (!app_)
      {
        set_promise_exception(promise, "vsomeip application is not available");
        return future;
      }
      if (!service_is_ready())
      {
        set_promise_exception(promise, "vsomeip service is not available");
        return future;
      }

      SerializedMessage serialized;
      Serialization<typename T::Request>::serialize_message(request.get(), &serialized);

      auto payload = vsomeip::runtime::get()->create_payload();
      const auto &raw = serialized.get_rcl_serialized_message();
      payload->set_data(
          reinterpret_cast<const vsomeip::byte_t *>(raw.buffer),
          static_cast<vsomeip::length_t>(raw.length));

      auto message = vsomeip::runtime::get()->create_request();
      message->set_service(service_id_);
      message->set_instance(instance_id_);
      message->set_method(method_id_);
      message->set_payload(payload);

      vsomeip::session_t session_id = 0;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!state_->alive.load(std::memory_order_acquire))
        {
          lock.unlock();
          set_promise_exception(promise, "vsomeip client is stopped");
          return future;
        }
        if (next_session_id_ == 0) next_session_id_ = 1;
        session_id = next_session_id_++;
        if (next_session_id_ == 0) next_session_id_ = 1;
        message->set_session(session_id);
        pending_by_session_[session_id] = promise;
      }

      try
      {
        app_->send(message);
      }
      catch (const std::exception &e)
      {
        (void)pop_pending_by_session(session_id);
        set_promise_exception(promise, e.what());
      }
      catch (...)
      {
        (void)pop_pending_by_session(session_id);
        set_promise_exception(promise, "vsomeip request send failed");
      }

      return future;
    }

    template <typename DurationT = std::chrono::nanoseconds>
    bool wait_for_service(const DurationT &timeout = std::chrono::nanoseconds(-1))
    {
      const auto timeout_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(timeout);
      const bool infinite = timeout_ns.count() < 0;
      const auto end_time = infinite
                                ? std::chrono::steady_clock::time_point::max()
                                : (std::chrono::steady_clock::now() + timeout_ns);
      std::unique_lock<std::mutex> lock(mutex_);
      while (ok() && state_->alive.load(std::memory_order_acquire))
      {
        if (service_is_ready()) return true;
        if (!infinite && std::chrono::steady_clock::now() >= end_time) break;
        const auto wait_slice = std::chrono::milliseconds(50);
        const auto wake_at = infinite
                                 ? (std::chrono::steady_clock::now() + wait_slice)
                                 : std::min(end_time, std::chrono::steady_clock::now() + wait_slice);
        cv_.wait_until(lock, wake_at, [this]() {
          return !ok() || !state_->alive.load(std::memory_order_acquire) || service_is_ready();
        });
      }
      return service_is_ready();
    }

    bool service_is_ready() const
    {
      return state_->alive.load(std::memory_order_acquire) && app_ &&
             (service_available_.load(std::memory_order_acquire) ||
              app_->is_available(service_id_, instance_id_));
    }

  private:
    struct CallbackState
    {
      std::mutex cb_mutex;
      std::atomic<bool> alive{true};
    };

    std::shared_ptr<PendingResponse> pop_pending_by_session(vsomeip::session_t session_id)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto it = pending_by_session_.find(session_id);
      if (it != pending_by_session_.end())
      {
        auto p = std::move(it->second);
        pending_by_session_.erase(it);
        return p;
      }
      // Fallback if router rewrote session ID and exactly one request is pending
      if (pending_by_session_.size() == 1)
      {
        auto p = std::move(pending_by_session_.begin()->second);
        pending_by_session_.clear();
        return p;
      }
      return nullptr;
    }

    void fail_pending_requests(const std::string &msg)
    {
      std::unordered_map<vsomeip::session_t, std::shared_ptr<PendingResponse>> pending;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        pending.swap(pending_by_session_);
      }
      for (auto &kv : pending)
      {
        set_promise_exception(kv.second, msg);
      }
    }

    static void set_promise_exception(
        const std::shared_ptr<PendingResponse> &promise, const std::string &msg)
    {
      if (!promise) return;
      try { promise->set_exception(std::make_exception_ptr(std::runtime_error(msg))); }
      catch (...) {}
    }

    std::shared_ptr<vsomeip::application> app_;
    std::string service_name_;
    vsomeip::service_t service_id_;
    vsomeip::instance_t instance_id_;
    vsomeip::method_t method_id_;
    std::atomic<bool> service_available_;
    std::shared_ptr<CallbackState> state_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    vsomeip::session_t next_session_id_{1};
    std::unordered_map<vsomeip::session_t, std::shared_ptr<PendingResponse>> pending_by_session_;
  };

  template <typename DurationT = std::chrono::nanoseconds>
  FutureReturnCode spin_until_future_complete(
      std::shared_ptr<lwrcl::Node> node,
      std::shared_ptr<FutureBase> future,
      const DurationT &timeout = std::chrono::nanoseconds(-1))
  {
    if (!future) return INTERRUPTED;
    const auto timeout_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(timeout);
    const auto poll_interval = std::chrono::milliseconds(1);
    if (timeout_ns.count() < 0)
    {
      while (ok() && (!node || !node->closed_.load()))
      {
        if (future->wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) return SUCCESS;
        if (node) node->try_spin_some();
        std::this_thread::sleep_for(poll_interval);
      }
      return INTERRUPTED;
    }

    const auto deadline = std::chrono::steady_clock::now() + timeout_ns;
    while (true)
    {
      if (future->wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) return SUCCESS;
      if (!ok() || (node && node->closed_.load())) return INTERRUPTED;
      auto now = std::chrono::steady_clock::now();
      if (now >= deadline) return TIMEOUT;
      if (node) node->try_spin_some();
      if (future->wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) return SUCCESS;
      now = std::chrono::steady_clock::now();
      if (now >= deadline) return TIMEOUT;
      auto remaining = deadline - now;
      std::this_thread::sleep_for(remaining < poll_interval ? remaining : poll_interval);
    }
  }

  template <typename ResponseT, typename DurationT = std::chrono::nanoseconds>
  FutureReturnCode spin_until_future_complete(
      std::shared_ptr<lwrcl::Node> node,
      const std::shared_future<ResponseT> &future,
      const DurationT &timeout = std::chrono::nanoseconds(-1))
  {
    const auto timeout_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(timeout);
    const auto poll_interval = std::chrono::milliseconds(1);
    if (timeout_ns.count() < 0)
    {
      while (ok() && (!node || !node->closed_.load()))
      {
        if (future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) return SUCCESS;
        if (node) node->try_spin_some();
        std::this_thread::sleep_for(poll_interval);
      }
      return INTERRUPTED;
    }

    const auto deadline = std::chrono::steady_clock::now() + timeout_ns;
    while (true)
    {
      if (future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) return SUCCESS;
      if (!ok() || (node && node->closed_.load())) return INTERRUPTED;
      auto now = std::chrono::steady_clock::now();
      if (now >= deadline) return TIMEOUT;
      if (node) node->try_spin_some();
      if (future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) return SUCCESS;
      now = std::chrono::steady_clock::now();
      if (now >= deadline) return TIMEOUT;
      auto remaining = deadline - now;
      std::this_thread::sleep_for(remaining < poll_interval ? remaining : poll_interval);
    }
  }

  namespace cdr_compat
  {
    template <typename Fn>
    struct second_arg;

    template <typename C, typename A1, typename A2>
    struct second_arg<void (C::*)(A1, A2)>
    {
      using type = A2;
    };

    template <typename Stream>
    constexpr auto not_key_arg()
    {
      using key_arg_t = typename second_arg<decltype(&Stream::set_mode)>::type;
      if constexpr (std::is_same<key_arg_t, bool>::value)
      {
        return false;
      }
      else
      {
        return key_arg_t::not_key;
      }
    }
  } // namespace cdr_compat

  template <typename T>
  class Serialization
  {
  public:
    static void serialize_message(const T *message, SerializedMessage *serialized_message)
    {
      if (message == nullptr || serialized_message == nullptr)
      {
        throw std::invalid_argument("message and serialized_message must not be null");
      }

      using namespace org::eclipse::cyclonedds::core::cdr;
      const auto not_key = cdr_compat::not_key_arg<cdr_stream>();

      basic_cdr_stream sizer(native_endian());
      if (!move(sizer, *message, not_key))
      {
        throw std::runtime_error("Failed to compute CDR serialized size");
      }
      const size_t payload_size = sizer.position();

      serialized_message->reserve(payload_size + 4);
      auto &raw = serialized_message->get_rcl_serialized_message();
      write_cdr_header(raw.buffer);

      basic_cdr_stream writer(native_endian());
      writer.set_buffer(raw.buffer + 4, payload_size);
      if (!write(writer, *message, not_key))
      {
        throw std::runtime_error("Failed to serialize message to CDR");
      }
      raw.length = payload_size + 4;
    }

    static void deserialize_message(const SerializedMessage *serialized_message, T *message)
    {
      if (serialized_message == nullptr || message == nullptr)
      {
        throw std::invalid_argument("serialized_message and message must not be null");
      }

      using namespace org::eclipse::cyclonedds::core::cdr;
      const auto not_key = cdr_compat::not_key_arg<cdr_stream>();

      const auto &raw = serialized_message->get_rcl_serialized_message();
      if (raw.buffer == nullptr || raw.length < 4)
      {
        throw std::runtime_error("SerializedMessage buffer is empty or truncated");
      }
      if (raw.length == 4)
      {
        *message = T{};
        return;
      }

      const endianness stream_endian =
          (static_cast<unsigned char>(raw.buffer[1]) & 0x01u)
              ? endianness::little_endian
              : endianness::big_endian;

      basic_cdr_stream reader(stream_endian);
      reader.set_buffer(raw.buffer + 4, raw.length - 4);
      if (!read(reader, *message, not_key))
      {
        throw std::runtime_error("Failed to deserialize CDR message");
      }
    }

  private:
    static org::eclipse::cyclonedds::core::cdr::endianness native_endian()
    {
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
      return org::eclipse::cyclonedds::core::cdr::endianness::big_endian;
#else
      return org::eclipse::cyclonedds::core::cdr::endianness::little_endian;
#endif
    }

    static void write_cdr_header(char *buffer)
    {
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
      buffer[0] = 0x00;
      buffer[1] = 0x00;
#else
      buffer[0] = 0x00;
      buffer[1] = 0x01;
#endif
      buffer[2] = 0x00;
      buffer[3] = 0x00;
    }
  };
} // namespace lwrcl

#define LWRCL_DEBUG(logger, ...) (logger).log(lwrcl::DEBUG, __VA_ARGS__)
#define LWRCL_INFO(logger, ...) (logger).log(lwrcl::INFO, __VA_ARGS__)
#define LWRCL_WARN(logger, ...) (logger).log(lwrcl::WARN, __VA_ARGS__)
#define LWRCL_ERROR(logger, ...) (logger).log(lwrcl::ERROR, __VA_ARGS__)

#endif // LWRCL_HPP_
