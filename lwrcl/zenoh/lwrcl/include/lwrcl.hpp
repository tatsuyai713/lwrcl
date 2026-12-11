#ifndef LWRCL_HPP_
#define LWRCL_HPP_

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

#include "callback_helpers.hpp"
#include "clock_time_duration.hpp"
#include "logger.hpp"
#include "parameter.hpp"
#include "publisher.hpp"
#include "qos.hpp"
#include "rate.hpp"
#include "serialized_message.hpp"
#include "subscription.hpp"
#include "timer.hpp"
#include "zenoh_header.hpp"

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

  class Node : public std::enable_shared_from_this<Node>
  {
  public:
    using SharedPtr = std::shared_ptr<Node>;

    struct NodeOptions
    {
      bool use_intra_process_comms_ = false;
      bool start_parameter_services_ = true;
      bool start_parameter_event_publisher_ = true;
      bool allow_undeclared_parameters_ = false;
      bool automatically_declare_parameters_from_overrides_ = false;

      NodeOptions &set_use_intra_process_comms(bool value) { use_intra_process_comms_ = value; return *this; }
      NodeOptions &use_intra_process_comms(bool value) { use_intra_process_comms_ = value; return *this; }
      bool use_intra_process_comms() const { return use_intra_process_comms_; }

      NodeOptions &set_allow_undeclared_parameters(bool value) { allow_undeclared_parameters_ = value; return *this; }
      NodeOptions &allow_undeclared_parameters(bool value) { allow_undeclared_parameters_ = value; return *this; }
      bool allow_undeclared_parameters() const { return allow_undeclared_parameters_; }

      NodeOptions &start_parameter_services(bool value) { start_parameter_services_ = value; return *this; }
      bool start_parameter_services() const { return start_parameter_services_; }

      NodeOptions &start_parameter_event_publisher(bool value) { start_parameter_event_publisher_ = value; return *this; }
      bool start_parameter_event_publisher() const { return start_parameter_event_publisher_; }

      NodeOptions &automatically_declare_parameters_from_overrides(bool value) { automatically_declare_parameters_from_overrides_ = value; return *this; }
      bool automatically_declare_parameters_from_overrides() const { return automatically_declare_parameters_from_overrides_; }

      // Parameter values that take precedence over the params file and
      // command line, e.g. {Parameter("use_sim_time", true)}.
      NodeOptions &parameter_overrides(const std::vector<Parameter> &value)
      {
        parameter_overrides_ = value;
        return *this;
      }
      const std::vector<Parameter> &parameter_overrides() const { return parameter_overrides_; }

    private:
      std::vector<Parameter> parameter_overrides_;
    };

    std::shared_ptr<ZenohParticipant> get_participant() const;
    const std::string &get_name() const;
    const std::string &get_namespace() const;
    std::string get_fully_qualified_name() const;
    Logger get_logger() const;
    const NodeOptions &get_node_options() const;

    template <typename T>
    std::shared_ptr<Publisher<T>> create_publisher(const std::string &topic, const uint16_t &depth)
    {
      return create_publisher<T>(topic, QoS(depth));
    }

    template <typename T>
    std::shared_ptr<Publisher<T>> create_publisher(const std::string &topic, const QoS &qos)
    {
      std::string full_topic = resolve_topic_name(topic);
      auto publisher = std::make_shared<Publisher<T>>(
          participant_, full_topic, qos, node_id_, namespace_, name_);
      {
        std::lock_guard<std::mutex> lock(entity_list_mutex_);
        publisher_list_.push_front(publisher);
      }
      return publisher;
    }

    template <typename T, typename... Args>
    std::shared_ptr<Publisher<T>> create_publisher(const std::string &topic, const QoS &qos, Args &&...)
    {
      return create_publisher<T>(topic, qos);
    }

    template <typename T>
    std::shared_ptr<Subscription<T>> create_subscription(
        const std::string &topic, const uint16_t &depth,
        std::function<void(std::shared_ptr<T>)> callback_function)
    {
      return create_subscription<T>(topic, QoS(depth), std::move(callback_function));
    }

    template <typename T>
    std::shared_ptr<Subscription<T>> create_subscription(
        const std::string &topic, const QoS &qos,
        std::function<void(std::shared_ptr<T>)> callback_function)
    {
      std::string full_topic = resolve_topic_name(topic);
      auto subscription = std::make_shared<Subscription<T>>(
          participant_, full_topic, qos, std::move(callback_function),
          callback_mutex_, node_id_, namespace_, name_);
      subscription->attach_to_node(node_cv_, node_cv_mutex_, node_data_pending_);
      {
        std::lock_guard<std::mutex> lock(entity_list_mutex_);
        subscription_list_.push_front(subscription);
        entity_generation_.fetch_add(1, std::memory_order_acq_rel);
      }
      notify_spin_wakeup();
      return subscription;
    }

    template <typename T, typename CallbackT, typename... Args>
    std::shared_ptr<Subscription<T>> create_subscription(
        const std::string &topic, const QoS &qos, CallbackT &&callback_function, Args &&...args)
    {
      (void)sizeof...(args);
      auto callback = detail::make_subscription_callback<T>(std::forward<CallbackT>(callback_function));
      return create_subscription<T>(topic, qos, std::move(callback));
    }

    template <typename T, typename CallbackT, typename... Args>
    std::shared_ptr<Subscription<T>> create_subscription(
        const std::string &topic, const uint16_t &depth, CallbackT &&callback_function, Args &&...args)
    {
      return create_subscription<T>(
          topic, QoS(depth), std::forward<CallbackT>(callback_function), std::forward<Args>(args)...);
    }

    template <typename T>
    std::shared_ptr<Subscription<T>> create_subscription(
        const std::string &topic, const uint16_t &depth,
        std::function<void(const T &)> callback_function)
    {
      return create_subscription<T>(topic, QoS(depth), std::move(callback_function));
    }

    template <typename T>
    std::shared_ptr<Subscription<T>> create_subscription(
        const std::string &topic, const QoS &qos,
        std::function<void(const T &)> callback_function)
    {
      auto wrapped = [cb = std::move(callback_function)](std::shared_ptr<T> msg) {
        if (cb && msg) cb(*msg);
      };
      return create_subscription<T>(topic, qos, std::function<void(std::shared_ptr<T>)>(std::move(wrapped)));
    }

    template <typename T>
    std::shared_ptr<Service<T>> create_service(
        const std::string &service_name,
        std::function<void(std::shared_ptr<typename T::Request>, std::shared_ptr<typename T::Response>)>
            callback_function)
    {
      std::string resolved = resolve_service_name(service_name);
      auto service = std::make_shared<Service<T>>(
          participant_, resolved, std::move(callback_function),
          callback_mutex_, node_id_, namespace_, name_);
      {
        std::lock_guard<std::mutex> lock(entity_list_mutex_);
        service_list_.push_front(service);
      }
      return service;
    }

    template <typename T, typename CallbackT, typename... Args>
    std::shared_ptr<Service<T>> create_service(
        const std::string &service_name, CallbackT &&callback_function, Args &&...)
    {
      using Request = typename T::Request;
      using Response = typename T::Response;
      using Callback = typename std::decay<CallbackT>::type;
      std::function<void(std::shared_ptr<Request>, std::shared_ptr<Response>)> callback =
          [callback = Callback(std::forward<CallbackT>(callback_function))](
              std::shared_ptr<Request> request, std::shared_ptr<Response> response) mutable {
            callback(request, response);
          };
      return create_service<T>(service_name, std::move(callback));
    }

    template <typename T>
    std::shared_ptr<Client<T>> create_client(const std::string &service_name)
    {
      std::string resolved = resolve_service_name(service_name);
      auto client = std::make_shared<Client<T>>(
          participant_, resolved, callback_mutex_, node_id_, namespace_, name_);
      {
        std::lock_guard<std::mutex> lock(entity_list_mutex_);
        client_list_.push_front(client);
      }
      return client;
    }

    template <typename T, typename... Args>
    std::shared_ptr<Client<T>> create_client(const std::string &service_name, const QoS &, Args &&...)
    {
      return create_client<T>(service_name);
    }

    template <typename Rep, typename Period>
    std::shared_ptr<TimerBase> create_timer(
        std::chrono::duration<Rep, Period> period, std::function<void()> callback_function)
    {
      auto timer = std::make_shared<TimerBase>(
          Duration(period), std::move(callback_function), callback_mutex_, *clock_);
      {
        std::lock_guard<std::mutex> lock(timer_list_mutex_);
        timer_list_.push_front(timer);
        entity_generation_.fetch_add(1, std::memory_order_acq_rel);
      }
      notify_spin_wakeup();
      return timer;
    }

    template <typename Rep, typename Period, typename CallbackT, typename... Args>
    std::shared_ptr<TimerBase> create_timer(
        std::chrono::duration<Rep, Period> period, CallbackT &&callback_function, Args &&...)
    {
      using Callback = typename std::decay<CallbackT>::type;
      std::function<void()> callback = [callback = Callback(std::forward<CallbackT>(callback_function))]() mutable {
        callback();
      };
      return create_timer(period, std::move(callback));
    }

    template <typename Rep, typename Period>
    std::shared_ptr<TimerBase> create_wall_timer(
        std::chrono::duration<Rep, Period> period, std::function<void()> callback_function)
    {
      auto timer = std::make_shared<TimerBase>(
          Duration(period), std::move(callback_function), callback_mutex_, Clock::ClockType::STEADY_TIME);
      {
        std::lock_guard<std::mutex> lock(timer_list_mutex_);
        timer_list_.push_front(timer);
        entity_generation_.fetch_add(1, std::memory_order_acq_rel);
      }
      notify_spin_wakeup();
      return timer;
    }

    template <typename Rep, typename Period, typename CallbackT, typename... Args>
    std::shared_ptr<TimerBase> create_wall_timer(
        std::chrono::duration<Rep, Period> period, CallbackT &&callback_function, Args &&...)
    {
      using Callback = typename std::decay<CallbackT>::type;
      std::function<void()> callback = [callback = Callback(std::forward<CallbackT>(callback_function))]() mutable {
        callback();
      };
      return create_wall_timer(period, std::move(callback));
    }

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

    void set_parameters(const std::vector<std::shared_ptr<ParameterBase>> &parameters);
    void set_parameters(const std::vector<Parameter> &parameters);
    bool declare_parameter(const std::string &name, const bool &default_value);
    int declare_parameter(const std::string &name, const int &default_value);
    int64_t declare_parameter(const std::string &name, const int64_t &default_value);
    double declare_parameter(const std::string &name, const double &default_value);
    std::string declare_parameter(const std::string &name, const std::string &default_value);
    std::string declare_parameter(const std::string &name, const char *default_value);
    std::vector<bool> declare_parameter(const std::string &name, const std::vector<bool> &default_value);
    std::vector<int> declare_parameter(const std::string &name, const std::vector<int> &default_value);
    std::vector<int64_t> declare_parameter(const std::string &name, const std::vector<int64_t> &default_value);
    std::vector<double> declare_parameter(const std::string &name, const std::vector<double> &default_value);
    std::vector<std::string> declare_parameter(const std::string &name, const std::vector<std::string> &default_value);
    std::vector<uint8_t> declare_parameter(const std::string &name, const std::vector<uint8_t> &default_value);

    template <typename T>
    T declare_parameter(const std::string &name) { return declare_parameter(name, T{}); }

    Parameter get_parameter(const std::string &name) const;
    bool get_parameter(const std::string &name, bool &bool_data) const;
    bool get_parameter(const std::string &name, int &int_data) const;
    bool get_parameter(const std::string &name, int64_t &int_data) const;
    bool get_parameter(const std::string &name, double &double_data) const;
    bool get_parameter(const std::string &name, std::string &string_data) const;
    bool get_parameter(const std::string &name, std::vector<bool> &out) const;
    bool get_parameter(const std::string &name, std::vector<int> &out) const;
    bool get_parameter(const std::string &name, std::vector<int64_t> &out) const;
    bool get_parameter(const std::string &name, std::vector<double> &out) const;
    bool get_parameter(const std::string &name, std::vector<std::string> &out) const;
    bool get_parameter(const std::string &name, std::vector<uint8_t> &out) const;

    template <typename T>
    bool get_parameter_or(const std::string &name, T &value, const T &alternative_value) const
    {
      if (get_parameter(name, value)) return true;
      value = alternative_value;
      return false;
    }

    bool has_parameter(const std::string &name) const
    {
      std::lock_guard<std::mutex> lock(parameters_mutex_);
      return parameters_.find(name) != parameters_.end();
    }
    void undeclare_parameter(const std::string &name)
    {
      std::lock_guard<std::mutex> lock(parameters_mutex_);
      parameters_.erase(name);
    }
    void set_parameter(const Parameter &param)
    {
      {
        std::lock_guard<std::mutex> lock(parameters_mutex_);
        parameters_[param.get_name()] = param;
      }
      on_parameter_set(param);
    }
    std::vector<Parameter> get_parameters(const std::vector<std::string> &names) const
    {
      std::vector<Parameter> result;
      result.reserve(names.size());
      for (const auto &n : names) result.push_back(get_parameter(n));
      return result;
    }
    std::vector<std::string> list_parameters(
        const std::vector<std::string> &prefixes, uint64_t /*depth*/) const
    {
      std::vector<std::string> result;
      std::lock_guard<std::mutex> lock(parameters_mutex_);
      for (const auto &kv : parameters_)
      {
        if (prefixes.empty())
        {
          result.push_back(kv.first);
        }
        else
        {
          for (const auto &prefix : prefixes)
          {
            if (kv.first.size() >= prefix.size() &&
                kv.first.substr(0, prefix.size()) == prefix)
            {
              result.push_back(kv.first);
              break;
            }
          }
        }
      }
      return result;
    }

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
    void init_zenoh_session(size_t domain_id);
    void notify_spin_wakeup();
    Parameter declare_parameter_impl(const std::string &name, const Parameter &default_param);

    std::shared_ptr<ZenohParticipant> participant_;
    std::optional<zenoh::LivelinessToken> node_lv_token_;
    uint32_t node_id_{0};
    std::shared_ptr<std::mutex> callback_mutex_;
    std::shared_ptr<std::condition_variable> node_cv_;
    std::shared_ptr<std::mutex> node_cv_mutex_;
    std::shared_ptr<std::atomic<bool>> node_data_pending_;
    Clock::SharedPtr clock_;
    std::string name_;
    std::string namespace_;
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

    std::string resolve_topic_name(const std::string &topic) const
    {
      if (!topic.empty() && topic.front() == '/') return topic;
      if (namespace_.empty() || namespace_ == "/") return "/" + topic;
      std::string ns = namespace_;
      if (ns.front() != '/') ns = "/" + ns;
      if (ns.back() != '/') ns += "/";
      return ns + topic;
    }

    std::string resolve_service_name(const std::string &service_name) const
    {
      return resolve_topic_name(service_name);
    }
  };

  namespace executors
  {
    class SingleThreadedExecutor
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

    class MultiThreadedExecutor
    {
    public:
      explicit MultiThreadedExecutor(size_t number_of_threads = 0);
      ~MultiThreadedExecutor();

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
  } // namespace executors

  class IService
  {
  public:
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
        const std::string &node_name = "lwrcl_node")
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
        queryable_.emplace(participant_->session().declare_queryable(
            zenoh::KeyExpr(q_key),
            [st](const zenoh::Query &query) {
              std::lock_guard<std::mutex> lock(st->mtx);
              if (!st->alive) return;
              st->pending.push_back(query.clone());
              st->cv.notify_one();
            },
            zenoh::closures::none));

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

    ~Service() override { stop(); }

    Service(const Service &) = delete;
    Service &operator=(const Service &) = delete;
    Service(Service &&) = delete;
    Service &operator=(Service &&) = delete;

    void stop() override
    {
      lv_token_.reset();
      queryable_.reset();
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

        auto response = std::make_shared<typename T::Response>();
        {
          std::unique_lock<std::mutex> lock;
          if (st.node_mutex) lock = std::unique_lock<std::mutex>(*st.node_mutex);
          if (!st.callback) return;
          st.callback(request, response);
        }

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
      srv_counter_.reset();
      lv_token_.reset();
    }

    SharedFuture async_send_request(SharedRequest request)
    {
      auto promise = std::make_shared<std::promise<SharedResponse>>();
      auto future = promise->get_future().share();

      if (!request)
      {
        set_promise_exception(promise, "Request pointer is null");
        return future;
      }
      if (!state_->alive.load(std::memory_order_acquire) || !participant_)
      {
        set_promise_exception(promise, "Zenoh client is stopped");
        return future;
      }

      std::vector<uint8_t> req_buf;
      try
      {
        req_buf = Serialization<typename T::Request>::serialize_to_vector(*request);
      }
      catch (const std::exception &e)
      {
        set_promise_exception(promise, std::string("Failed to serialize request: ") + e.what());
        return future;
      }

      const int64_t seq = seq_.fetch_add(1, std::memory_order_relaxed);
      zenoh_compat::AttachmentData att(seq, zenoh_compat::now_ns(), gid_);

      zenoh::Session::GetOptions get_opts;
      get_opts.payload = zenoh::Bytes(std::move(req_buf));
      get_opts.attachment = att.serialize_to_zbytes();
      get_opts.target = Z_QUERY_TARGET_ALL;
      get_opts.consolidation = zenoh::ConsolidationMode::Z_CONSOLIDATION_MODE_NONE;

      auto resolved = std::make_shared<std::atomic<bool>>(false);
      auto st = state_;
      try
      {
        participant_->session().get(
            zenoh::KeyExpr(srv_key_),
            "",
            [promise, resolved, st](const zenoh::Reply &reply) {
              if (!st->alive.load(std::memory_order_acquire)) return;
              if (!reply.is_ok()) return;
              if (resolved->exchange(true, std::memory_order_acq_rel)) return;

              try
              {
                const std::vector<uint8_t> resp_bytes = reply.get_ok().get_payload().as_vector();
                if (resp_bytes.size() < 4)
                {
                  set_promise_exception(promise, "Zenoh service response payload too short");
                  return;
                }
                auto resp = std::make_shared<typename T::Response>();
                Serialization<typename T::Response>::deserialize_from_buffer(
                    resp_bytes.data(), resp_bytes.size(), resp.get());
                promise->set_value(std::move(resp));
              }
              catch (const std::exception &e)
              {
                set_promise_exception(promise, std::string("Zenoh response error: ") + e.what());
              }
            },
            [promise, resolved]() {
              if (!resolved->exchange(true, std::memory_order_acq_rel))
              {
                set_promise_exception(promise, "Zenoh service query closed without reply");
              }
            },
            std::move(get_opts));
      }
      catch (const std::exception &e)
      {
        if (!resolved->exchange(true, std::memory_order_acq_rel))
        {
          set_promise_exception(promise, e.what());
        }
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
      const auto &raw = serialized_message->get_rcl_serialized_message();
      deserialize_from_buffer(reinterpret_cast<const uint8_t *>(raw.buffer), raw.length, message);
    }

    // Serializes into a fresh buffer (4-byte encapsulation header + CDR payload).
    static std::vector<uint8_t> serialize_to_vector(const T &message)
    {
      using namespace org::eclipse::cyclonedds::core::cdr;
      const auto not_key = cdr_compat::not_key_arg<cdr_stream>();

      basic_cdr_stream sizer(native_endian());
      if (!move(sizer, message, not_key))
      {
        throw std::runtime_error("Failed to compute CDR serialized size");
      }
      const size_t payload_size = sizer.position();

      std::vector<uint8_t> buf(payload_size + 4);
      char *raw = reinterpret_cast<char *>(buf.data());
      write_cdr_header(raw);

      basic_cdr_stream writer(native_endian());
      writer.set_buffer(raw + 4, payload_size);
      if (!write(writer, message, not_key))
      {
        throw std::runtime_error("Failed to serialize message to CDR");
      }
      return buf;
    }

    // Deserializes an encapsulated CDR buffer (header + payload).
    static void deserialize_from_buffer(const uint8_t *data, size_t length, T *message)
    {
      if (message == nullptr)
      {
        throw std::invalid_argument("message must not be null");
      }
      if (data == nullptr || length < 4)
      {
        throw std::runtime_error("CDR buffer is empty or truncated");
      }
      if (length == 4)
      {
        *message = T{};
        return;
      }

      using namespace org::eclipse::cyclonedds::core::cdr;
      const auto not_key = cdr_compat::not_key_arg<cdr_stream>();
      const endianness stream_endian =
          (data[1] & 0x01u) ? endianness::little_endian : endianness::big_endian;

      basic_cdr_stream reader(stream_endian);
      reader.set_buffer(const_cast<char *>(reinterpret_cast<const char *>(data)) + 4, length - 4);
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
