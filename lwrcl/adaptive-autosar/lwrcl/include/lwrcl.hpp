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

    // Getters
    std::shared_ptr<AutosarDomainParticipant> get_participant() const;
    // As rclcpp: C strings that stay valid for the life of the node.
    const char *get_name() const;
    const char *get_namespace() const;
    const char *get_fully_qualified_name() const;
    const NodeOptions &get_node_options() const;
    Logger get_logger() const;

  private:
    friend class core::NodeTopics<Node, Publisher, Subscription>;

    template <typename T>
    std::shared_ptr<Publisher<T>> make_transport_publisher(
        const std::string &full_topic, const QoS &qos)
    {
      auto publisher =
          std::make_shared<Publisher<T>>(participant_.get(), full_topic, qos);
      return publisher;
    }

    template <typename T>
    std::shared_ptr<Subscription<T>> make_transport_subscription(
        const std::string &full_topic, const QoS &qos,
        std::function<void(std::shared_ptr<T>)> callback_function)
    {
      auto subscription = std::make_shared<Subscription<T>>(
          participant_.get(), full_topic, qos, std::move(callback_function), callback_mutex_);
      return subscription;
    }

    void notify_spin_wakeup() {} // Wait set rebuilt on the next spin.

    friend class core::NodeEntities<Node, Service, Client>;

    template <typename T, typename Callback>
    std::shared_ptr<Service<T>> make_transport_service(const std::string &resolved, Callback callback_function)
    {
      return std::make_shared<Service<T>>(
          participant_.get(), resolved,
          std::move(callback_function), callback_mutex_);
    }

    template <typename T>
    std::shared_ptr<Client<T>> make_transport_client(const std::string &resolved)
    {
      return std::make_shared<Client<T>>(
          participant_.get(), resolved, callback_mutex_);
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

    std::shared_ptr<AutosarDomainParticipant> participant_;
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
      void cancel();
      void clear();
      void spin();
      void spin_some();

    private:
      std::vector<Node::SharedPtr> nodes_;
      mutable std::mutex mutex_;
      std::atomic<bool> stop_flag_{true};
    };

#if LWRCL_HAS_MULTI_EXECUTOR
    class MultiThreadedExecutor : public Executor
    {
    public:
      MultiThreadedExecutor();
      MultiThreadedExecutor(const ExecutorOptions &, size_t threads = 0)
          : MultiThreadedExecutor() { (void)threads; }
      ~MultiThreadedExecutor() override;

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

#include "core/dds_service.inc"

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

#include "core/dds_client.inc"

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
