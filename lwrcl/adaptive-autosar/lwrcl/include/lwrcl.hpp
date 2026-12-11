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

#include <ara/core/initialization.h>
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

    // Getters
    std::shared_ptr<AutosarDomainParticipant> get_participant() const;
    const std::string &get_name() const;
    const std::string &get_namespace() const;
    std::string get_fully_qualified_name() const;
    const NodeOptions &get_node_options() const;
    Logger get_logger() const;

    template <typename T>
    std::shared_ptr<Publisher<T>> create_publisher(const std::string &topic, const uint16_t &depth)
    {
      return create_publisher<T>(topic, QoS(depth));
    }

    template <typename T>
    std::shared_ptr<Publisher<T>> create_publisher(const std::string &topic, const QoS &qos)
    {
      auto publisher =
          std::make_shared<Publisher<T>>(participant_.get(), resolve_topic_name(topic), qos);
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
      auto subscription = std::make_shared<Subscription<T>>(
          participant_.get(), resolve_topic_name(topic), qos, std::move(callback_function), callback_mutex_);
      {
        std::lock_guard<std::mutex> lock(entity_list_mutex_);
        subscription_list_.push_front(subscription);
        entity_generation_.fetch_add(1, std::memory_order_acq_rel);
      }
      return subscription;
    }

    template <typename T, typename CallbackT, typename... Args>
    std::shared_ptr<Subscription<T>> create_subscription(
        const std::string &topic, const QoS &qos, CallbackT &&callback_function, Args &&...)
    {
      auto callback = detail::make_subscription_callback<T>(std::forward<CallbackT>(callback_function));
      return create_subscription<T>(topic, qos, std::move(callback));
    }

    template <typename T, typename CallbackT, typename... Args>
    std::shared_ptr<Subscription<T>> create_subscription(
        const std::string &topic, const uint16_t &depth, CallbackT &&callback_function, Args &&... args)
    {
      return create_subscription<T>(
          topic, QoS(depth), std::forward<CallbackT>(callback_function), std::forward<Args>(args)...);
    }

    template <typename T>
    std::shared_ptr<Service<T>> create_service(
        const std::string &service_name,
        std::function<void(std::shared_ptr<typename T::Request>, std::shared_ptr<typename T::Response>)>
            callback_function)
    {
      auto service = std::make_shared<Service<T>>(
          participant_.get(), resolve_service_name(service_name),
          std::move(callback_function), callback_mutex_);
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
      using Callback = std::decay_t<CallbackT>;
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
      auto client = std::make_shared<Client<T>>(
          participant_.get(), resolve_service_name(service_name), callback_mutex_);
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
      auto duration = Duration(period);
      auto timer = std::make_shared<TimerBase>(
          duration, std::move(callback_function), callback_mutex_, *clock_);
      {
        std::lock_guard<std::mutex> lock(timer_list_mutex_);
        timer_list_.push_front(timer);
        entity_generation_.fetch_add(1, std::memory_order_acq_rel);
      }
      return timer;
    }

    template <typename Rep, typename Period, typename CallbackT, typename... Args>
    std::shared_ptr<TimerBase> create_timer(
        std::chrono::duration<Rep, Period> period, CallbackT &&callback_function, Args &&...)
    {
      using Callback = std::decay_t<CallbackT>;
      std::function<void()> callback = [callback = Callback(std::forward<CallbackT>(callback_function))]() mutable {
        callback();
      };
      return create_timer(period, std::move(callback));
    }

    template <typename Rep, typename Period>
    std::shared_ptr<TimerBase> create_wall_timer(
        std::chrono::duration<Rep, Period> period, std::function<void()> callback_function)
    {
      auto duration = Duration(period);
      auto timer = std::make_shared<TimerBase>(
          duration, std::move(callback_function), callback_mutex_, Clock::ClockType::STEADY_TIME);
      {
        std::lock_guard<std::mutex> lock(timer_list_mutex_);
        timer_list_.push_front(timer);
        entity_generation_.fetch_add(1, std::memory_order_acq_rel);
      }
      return timer;
    }

    template <typename Rep, typename Period, typename CallbackT, typename... Args>
    std::shared_ptr<TimerBase> create_wall_timer(
        std::chrono::duration<Rep, Period> period, CallbackT &&callback_function, Args &&...)
    {
      using Callback = std::decay_t<CallbackT>;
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
    static std::shared_ptr<Node> make_shared(std::shared_ptr<AutosarDomainParticipant> participant);
    static std::shared_ptr<Node> make_shared(std::shared_ptr<AutosarDomainParticipant> participant, const std::string &name);
    static std::shared_ptr<Node> make_shared(std::shared_ptr<AutosarDomainParticipant> participant, const std::string &name, const std::string &ns);

    friend void lwrcl::spin(std::shared_ptr<Node> node);
    friend void lwrcl::spin_some(std::shared_ptr<Node> node);

    virtual void shutdown();
    virtual Clock::SharedPtr get_clock();
    Time now() { return get_clock()->now(); }

    // Public constructors so std::make_shared<Node>(...) works like rclcpp::Node
    explicit Node(int domain_id);
    Node(int domain_id, const std::string &name);
    Node(int domain_id, const std::string &name, const std::string &ns);
    Node(int domain_id, const std::string &name, const std::string &ns, const NodeOptions &options);
    explicit Node(const std::string &name);
    Node(const std::string &name, const NodeOptions &options)
        : Node(name, "", options) {}
    Node(const std::string &name, const std::string &ns);
    Node(const std::string &name, const std::string &ns, const NodeOptions &options);
    explicit Node(std::shared_ptr<AutosarDomainParticipant> participant);
    Node(std::shared_ptr<AutosarDomainParticipant> participant, const std::string &name);
    Node(std::shared_ptr<AutosarDomainParticipant> participant, const std::string &name, const std::string &ns);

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
    std::vector<double> declare_parameter(const std::string &name, const std::vector<double> &default_value);
    std::vector<std::string> declare_parameter(const std::string &name, const std::vector<std::string> &default_value);
    std::vector<uint8_t> declare_parameter(const std::string &name, const std::vector<uint8_t> &default_value);
    Parameter get_parameter(const std::string &name) const;
    bool get_parameter(const std::string &name, bool &bool_data) const;
    bool get_parameter(const std::string &name, int &int_data) const;
    bool get_parameter(const std::string &name, int64_t &int_data) const;
    bool get_parameter(const std::string &name, double &double_data) const;
    bool get_parameter(const std::string &name, std::string &string_data) const;
    bool get_parameter(const std::string &name, Parameter &param) const;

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
      for (const auto &n : names)
      {
        result.push_back(get_parameter(n));
      }
      return result;
    }
    std::vector<std::string> list_parameters(
        const std::vector<std::string> &prefixes, uint64_t /*depth*/ = 0) const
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
                kv.first.compare(0, prefix.size(), prefix) == 0)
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

    std::shared_ptr<AutosarDomainParticipant> participant_;
    std::shared_ptr<std::mutex> callback_mutex_;
    std::shared_ptr<std::condition_variable> node_cv_;
    std::shared_ptr<std::mutex> node_cv_mutex_;
    std::shared_ptr<std::atomic<bool>> node_data_pending_;
    Clock::SharedPtr clock_;
    std::string name_;
    std::string namespace_;
    NodeOptions node_options_;
    std::atomic<bool> stop_flag_{false};
    bool participant_owned_;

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
      if (namespace_.empty() || namespace_ == "/")
      {
        return "rt/";
      }
      std::string ns = namespace_;
      if (ns.front() == '/')
      {
        ns = ns.substr(1);
      }
      if (!ns.empty() && ns.back() != '/')
      {
        ns += '/';
      }
      return "rt/" + ns;
    }

    std::string resolve_topic_name(const std::string &topic) const
    {
      if (!topic.empty() && topic[0] == '/')
      {
        return "rt" + topic;
      }
      return get_topic_prefix() + topic;
    }

    std::string resolve_service_name(const std::string &service_name) const
    {
      if (!service_name.empty() && service_name[0] == '/')
      {
        return service_name.substr(1);
      }
      if (namespace_.empty() || namespace_ == "/")
      {
        return service_name;
      }
      std::string ns = namespace_;
      if (ns.front() == '/')
      {
        ns = ns.substr(1);
      }
      if (!ns.empty() && ns.back() != '/')
      {
        ns += '/';
      }
      return ns + service_name;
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
      void cancel();
      void clear();
      void spin();
      void spin_some();

    private:
      std::vector<Node::SharedPtr> nodes_;
      mutable std::mutex mutex_;
      std::atomic<bool> stop_flag_{true};
    };

    class MultiThreadedExecutor
    {
    public:
      MultiThreadedExecutor();
      ~MultiThreadedExecutor();

      MultiThreadedExecutor(const MultiThreadedExecutor &) = delete;
      MultiThreadedExecutor &operator=(const MultiThreadedExecutor &) = delete;
      MultiThreadedExecutor(MultiThreadedExecutor &&) = delete;
      MultiThreadedExecutor &operator=(MultiThreadedExecutor &&) = delete;

      void add_node(Node::SharedPtr node);
      void remove_node(Node::SharedPtr node);
      void cancel();
      void clear();
      void spin();
      void spin_some();
      int get_number_of_threads() const;

    private:
      std::vector<Node::SharedPtr> nodes_;
      std::vector<std::thread> threads_;
      mutable std::mutex mutex_;
      std::atomic<bool> stop_flag_{true};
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

    Service(
        AutosarDomainParticipant *participant, const std::string &service_name,
        std::function<void(std::shared_ptr<typename T::Request>, std::shared_ptr<typename T::Response>)>
            callback_function,
        std::shared_ptr<std::mutex> node_mutex)
        : IService(),
          std::enable_shared_from_this<Service<T>>(),
          participant_(participant),
          service_name_(service_name),
          callback_function_(std::move(callback_function)),
          request_callback_function_(),
          publisher_(nullptr),
          subscription_(nullptr),
          request_topic_name_(service_name_ + "_Request"),
          response_topic_name_(service_name_ + "_Response"),
          stopped_(false)
    {
      RMWQoSProfile rmw_qos_profile_services = rmw_qos_profile_services_default;
      QoS service_qos(KeepLast(10), rmw_qos_profile_services);

      publisher_ = std::make_shared<Publisher<typename T::Response>>(
          participant_, std::string("rp/") + response_topic_name_, service_qos);

      request_callback_function_ = [this](std::shared_ptr<typename T::Request> request) {
        if (stopped_.load())
        {
          return;
        }
        auto response = std::make_shared<typename T::Response>();
        callback_function_(request, response);
        if (!stopped_.load() && publisher_)
        {
          publisher_->publish(response);
        }
      };

      subscription_ = std::make_shared<Subscription<typename T::Request>>(
          participant_, std::string("rp/") + request_topic_name_, service_qos,
          request_callback_function_,
          node_mutex ? std::move(node_mutex) : std::make_shared<std::mutex>());
    }

    ~Service()
    {
      stop();
    }

    Service(const Service &) = delete;
    Service &operator=(const Service &) = delete;
    Service(Service &&) = delete;
    Service &operator=(Service &&) = delete;

    void stop() override
    {
      if (stopped_.exchange(true))
      {
        return;
      }
      if (subscription_)
      {
        subscription_->stop();
      }
      subscription_.reset();
      publisher_.reset();
    }

  private:
    AutosarDomainParticipant *participant_;
    std::string service_name_;
    std::function<void(std::shared_ptr<typename T::Request>, std::shared_ptr<typename T::Response>)>
        callback_function_;
    std::function<void(std::shared_ptr<typename T::Request>)> request_callback_function_;
    std::shared_ptr<Publisher<typename T::Response>> publisher_;
    std::shared_ptr<Subscription<typename T::Request>> subscription_;
    std::string request_topic_name_;
    std::string response_topic_name_;
    std::atomic<bool> stopped_;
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
        : FutureBase(), future_(std::move(future))
    {
    }

    TypedFuture(const TypedFuture &) = delete;
    TypedFuture &operator=(const TypedFuture &) = delete;
    TypedFuture(TypedFuture &&) = default;
    TypedFuture &operator=(TypedFuture &&) = default;

    std::future_status wait_for(std::chrono::milliseconds timeout) override
    {
      return future_.wait_for(timeout);
    }

    std::shared_ptr<T> get()
    {
      return future_.get();
    }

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
        AutosarDomainParticipant *participant, const std::string &service_name,
        std::shared_ptr<std::mutex> /*node_mutex*/)
        : IClient(),
          std::enable_shared_from_this<Client<T>>(),
          participant_(participant),
          service_name_(service_name),
          response_(nullptr),
          publisher_(nullptr),
          subscription_(nullptr),
          request_topic_name_(service_name_ + "_Request"),
          response_topic_name_(service_name_ + "_Response"),
          mutex_(),
          cv_(),
          response_received_(false),
          stopped_(false)
    {
      RMWQoSProfile rmw_qos_profile_services = rmw_qos_profile_services_default;
      QoS client_qos(KeepLast(10), rmw_qos_profile_services);

      publisher_ = std::make_shared<Publisher<typename T::Request>>(
          participant_, std::string("rp/") + request_topic_name_, client_qos);

      // Dedicated mutex so Client::handle_response does not deadlock with Node::callback_mutex_
      subscription_ = std::make_shared<Subscription<typename T::Response>>(
          participant_, std::string("rp/") + response_topic_name_, client_qos,
          std::function<void(std::shared_ptr<typename T::Response>)>(
              [this](std::shared_ptr<typename T::Response> resp) { handle_response(std::move(resp)); }),
          std::make_shared<std::mutex>());
    }

    ~Client()
    {
      stop();
    }

    Client(const Client &) = delete;
    Client &operator=(const Client &) = delete;
    Client(Client &&) = delete;
    Client &operator=(Client &&) = delete;

    void handle_response(std::shared_ptr<typename T::Response> response)
    {
      if (stopped_.load())
      {
        return;
      }
      std::shared_ptr<std::promise<std::shared_ptr<typename T::Response>>> promise;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!response_promises_.empty())
        {
          promise = response_promises_.front();
          response_promises_.pop();
        }
        response_ = response;
        response_received_ = true;
      }
      cv_.notify_one();

      if (promise)
      {
        promise->set_value(response);
      }
    }

    void stop() override
    {
      if (stopped_.exchange(true))
      {
        return;
      }
      std::shared_ptr<Subscription<typename T::Response>> sub;
      std::shared_ptr<Publisher<typename T::Request>> pub;
      std::queue<std::shared_ptr<std::promise<SharedResponse>>> pending;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        sub = std::move(subscription_);
        pub = std::move(publisher_);
        std::swap(pending, response_promises_);
      }
      if (sub)
      {
        sub->stop();
      }
      sub.reset();
      pub.reset();

      while (!pending.empty())
      {
        try
        {
          pending.front()->set_exception(
              std::make_exception_ptr(std::runtime_error("Client stopped while waiting for response")));
        }
        catch (...)
        {
        }
        pending.pop();
      }
      cv_.notify_all();
    }

    SharedFuture async_send_request(SharedRequest request)
    {
      auto promise = std::make_shared<std::promise<SharedResponse>>();
      auto future = promise->get_future().share();

      if (!request)
      {
        promise->set_exception(std::make_exception_ptr(std::invalid_argument("Request must not be null")));
        return future;
      }

      std::shared_ptr<Publisher<typename T::Request>> pub;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopped_.load() || !publisher_)
        {
          promise->set_exception(std::make_exception_ptr(std::runtime_error("Client is stopped")));
          return future;
        }
        pub = publisher_;
        response_promises_.push(promise);
      }

      pub->publish(request);
      return future;
    }

    template <typename Duration>
    bool wait_for_service(const Duration &timeout)
    {
      auto start_time = std::chrono::steady_clock::now();
      auto end_time = start_time + timeout;

      while (std::chrono::steady_clock::now() < end_time)
      {
        if (stopped_.load() || !ok())
        {
          return false;
        }
        if (service_is_ready())
        {
          return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }

      return !stopped_.load() && ok() && service_is_ready();
    }

    bool service_is_ready() const
    {
      std::lock_guard<std::mutex> lock(mutex_);
      return !stopped_.load() && subscription_ &&
             subscription_->get_publisher_count() > 0;
    }

  private:
    AutosarDomainParticipant *participant_;
    std::string service_name_;
    std::shared_ptr<typename T::Response> response_;
    std::queue<std::shared_ptr<std::promise<std::shared_ptr<typename T::Response>>>> response_promises_;
    std::shared_ptr<Publisher<typename T::Request>> publisher_;
    std::shared_ptr<Subscription<typename T::Response>> subscription_;
    std::string request_topic_name_;
    std::string response_topic_name_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::atomic<bool> response_received_{false};
    std::atomic<bool> stopped_;
  };

  template <typename Duration>
  FutureReturnCode spin_until_future_complete(
      std::shared_ptr<lwrcl::Node> node, std::shared_ptr<FutureBase> future, const Duration &timeout)
  {
    if (!future)
    {
      return INTERRUPTED;
    }
    const auto timeout_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(timeout);
    const auto poll_interval = std::chrono::milliseconds(1);
    if (timeout_ns.count() < 0)
    {
      while (ok() && (!node || !node->closed_.load()))
      {
        if (future->wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
        {
          return SUCCESS;
        }
        if (node)
        {
          node->try_spin_some();
        }
        std::this_thread::sleep_for(poll_interval);
      }
      return INTERRUPTED;
    }

    const auto deadline = std::chrono::steady_clock::now() + timeout_ns;
    while (true)
    {
      if (future->wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
      {
        return SUCCESS;
      }
      if (!ok() || (node && node->closed_.load()))
      {
        return INTERRUPTED;
      }
      auto now = std::chrono::steady_clock::now();
      if (now >= deadline)
      {
        return TIMEOUT;
      }
      if (node)
      {
        node->try_spin_some();
      }
      if (future->wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
      {
        return SUCCESS;
      }
      now = std::chrono::steady_clock::now();
      if (now >= deadline)
      {
        return TIMEOUT;
      }
      auto remaining = deadline - now;
      std::this_thread::sleep_for(remaining < poll_interval ? remaining : poll_interval);
    }
  }

  template <typename ResponseT, typename Duration>
  FutureReturnCode spin_until_future_complete(
      std::shared_ptr<lwrcl::Node> node, const std::shared_future<ResponseT> &future, const Duration &timeout)
  {
    if (!future.valid())
    {
      return INTERRUPTED;
    }
    const auto timeout_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(timeout);
    const auto poll_interval = std::chrono::milliseconds(1);
    if (timeout_ns.count() < 0)
    {
      while (ok() && (!node || !node->closed_.load()))
      {
        if (future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
        {
          return SUCCESS;
        }
        if (node)
        {
          node->try_spin_some();
        }
        std::this_thread::sleep_for(poll_interval);
      }
      return INTERRUPTED;
    }

    const auto deadline = std::chrono::steady_clock::now() + timeout_ns;
    while (true)
    {
      if (future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
      {
        return SUCCESS;
      }
      if (!ok() || (node && node->closed_.load()))
      {
        return INTERRUPTED;
      }
      auto now = std::chrono::steady_clock::now();
      if (now >= deadline)
      {
        return TIMEOUT;
      }
      if (node)
      {
        node->try_spin_some();
      }
      if (future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
      {
        return SUCCESS;
      }
      now = std::chrono::steady_clock::now();
      if (now >= deadline)
      {
        return TIMEOUT;
      }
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
