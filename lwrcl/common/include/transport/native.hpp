#pragma once

#include "transport/inprocess.hpp"
#include "core/client_requests.hpp"
#include <future>
#include <thread>

namespace lwrcl::native
{
  using Context = inprocess::Context;

  namespace rpc
  {
    template <class T>
    struct Envelope
    {
      std::string client;
      uint64_t sequence;
      std::shared_ptr<const T> body;
    };

    inline std::string name(std::string service)
    {
      if (service.empty()) throw std::invalid_argument("Empty service name");
      return "/_rpc" + (service.front() == '/' ? service : "/" + service);
    }
  } // namespace rpc

  template <class T>
  struct Codec<rpc::Envelope<T>, std::enable_if_t<has_codec<T>>>
  {
    static void encode(Packet &packet, const rpc::Envelope<T> &value)
    {
      packet.put(value.client);
      packet.put(value.sequence);
      Codec<T>::encode(packet, *value.body);
    }

    static rpc::Envelope<T> decode(Reader &reader, const BufferHandle &buffer)
    {
      auto client = reader.string();
      if (client.empty() || client.size() > 64 ||
          client.find_first_not_of("0123456789-") != std::string::npos)
        throw std::invalid_argument("Invalid RPC client id");
      auto sequence = reader.get<uint64_t>();
      return {std::move(client), sequence, decode_sample<T>(reader, buffer)};
    }
  };

  // Base of every native service client (rclcpp::ClientBase).
  class ClientBase
  {
  public:
    using SharedPtr = std::shared_ptr<ClientBase>;
    virtual ~ClientBase() = default;
  };

  template <class Service>
  class Client : public ClientBase
  {
    using Request = typename Service::Request;
    using Response = typename Service::Response;
    using Call = rpc::Envelope<Request>;
    using Reply = rpc::Envelope<Response>;

  public:
    using SharedPtr = std::shared_ptr<Client<Service>>;
    using SharedRequest = std::shared_ptr<Request>;
    using SharedResponse = std::shared_ptr<Response>;

  private:
    const std::string id_ = unique_id();
    std::string service_;
    std::atomic<uint64_t> next_{0};
    std::shared_ptr<inprocess::Publisher<Call>> writer_;

  public:
    // async_send_request(request[, callback]) as rclcpp (FutureAndRequestId, ...), and
    // remove_pending_request / prune_pending_requests / prune_requests_older_than.
    LWRCL_CLIENT_REQUEST_API(Response)

    Client(inprocess::Node &node, const std::string &service)
        : service_(service), writer_(node.create_publisher<Call>(service + "/request", 32))
    {
      // Replies arrive on the node's spin thread, so a callback given to
      // async_send_request runs there too, as in rclcpp.
      node.create_subscription<Reply>(service + "/reply/" + id_, 32,
          [weak = std::weak_ptr<::lwrcl::detail::PendingRequests<Response>>(pending_requests_), id = id_](
              const Reply &reply) {
            auto pending = weak.lock();
            if (!pending || reply.client != id) return;
            pending->complete(static_cast<int64_t>(reply.sequence), std::make_shared<Response>(*reply.body));
          });
    }

    bool service_is_ready() const { return writer_->get_subscription_count() == 1; }
    // Without the "/_rpc" prefix of the native request topic.
    const char *get_service_name() const { return service_.c_str() + 5; }

    template <typename DurationT = std::chrono::nanoseconds>
    bool wait_for_service(const DurationT &timeout_in = std::chrono::nanoseconds(-1)) const
    {
      const auto timeout = std::chrono::duration_cast<std::chrono::nanoseconds>(timeout_in);
      auto start = std::chrono::steady_clock::now();
      do
      {
        if (service_is_ready()) return true;
        if (timeout.count() >= 0 && std::chrono::steady_clock::now() - start >= timeout) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      } while (true);
    }

  private:
    // Throws (as before) for a missing request, no or several servers, or more than 32
    // outstanding requests.
    int64_t send_request_impl(SharedRequest request,
                              typename ::lwrcl::detail::PendingRequests<Response>::Complete complete)
    {
      if (!request) throw std::invalid_argument("Missing RPC request");
      if (writer_->get_subscription_count() != 1)
        throw std::runtime_error("Expected exactly one service server");
      if (pending_requests_->size() >= 32) throw std::runtime_error("Too many outstanding requests");
      const auto sequence = ++next_;
      pending_requests_->add(static_cast<int64_t>(sequence), std::move(complete));
      try
      {
        writer_->publish(Call{id_, sequence, std::move(request)});
      }
      catch (...)
      {
        pending_requests_->remove(static_cast<int64_t>(sequence));
        throw;
      }
      return static_cast<int64_t>(sequence);
    }
  };

  // Base of every native service server (rclcpp::ServiceBase).
  class ServiceBase
  {
  public:
    using SharedPtr = std::shared_ptr<ServiceBase>;
    virtual ~ServiceBase() = default;
  };

  // A service server: the request subscription plus, for rclcpp's deferred-response callbacks, the
  // requests that still wait for send_response().
  template <class ServiceT>
  class Service : public ServiceBase
  {
    using Response = typename ServiceT::Response;
    using Reply = rpc::Envelope<Response>;

  public:
    using SharedPtr = std::shared_ptr<Service<ServiceT>>;
    struct Deferred
    {
      std::mutex mutex;
      std::map<int64_t, std::pair<std::string, uint64_t>> pending; // id -> (client, sequence)
      int64_t next = 1;
    };

    Service(std::shared_ptr<Context> graph, std::string service, std::shared_ptr<Deferred> deferred,
            std::shared_ptr<inprocess::Pending> subscription)
        : graph_(std::move(graph)), service_(std::move(service)), deferred_(std::move(deferred)),
          subscription_(std::move(subscription)) {}

    const char *get_service_name() const { return service_.c_str() + 5; } // without "/_rpc"

    // rmw_request_id_t-like header: its sequence_number is the id the deferred callback got.
    template <class Header>
    void send_response(Header &request_header, Response &response)
    {
      std::pair<std::string, uint64_t> to;
      {
        std::lock_guard<std::mutex> lock(deferred_->mutex);
        auto it = deferred_->pending.find(static_cast<int64_t>(request_header.sequence_number));
        if (it == deferred_->pending.end())
          throw std::runtime_error("send_response: unknown request id for service " + std::string(get_service_name()));
        to = std::move(it->second);
        deferred_->pending.erase(it);
      }
      inprocess::Publisher<Reply> reply(graph_, service_ + "/reply/" + to.first);
      reply.publish(Reply{to.first, to.second, std::make_shared<Response>(response)});
    }

  private:
    std::shared_ptr<Context> graph_;
    std::string service_;
    std::shared_ptr<Deferred> deferred_;
    std::shared_ptr<inprocess::Pending> subscription_;
  };

  class Node : public inprocess::Node
  {
    std::shared_ptr<Context> graph_;

  public:
    explicit Node(std::shared_ptr<Context> context)
        : inprocess::Node(context), graph_(std::move(context)) {}

    template <class Service, class Callback>
    auto create_service(const std::string &name, Callback callback)
    {
      using Request = typename Service::Request;
      using Response = typename Service::Response;
      using Call = rpc::Envelope<Request>;
      using Reply = rpc::Envelope<Response>;
      auto service = rpc::name(name);
      auto subscription = create_subscription<Call>(service + "/request", 32,
          [graph = graph_, service, cb = std::move(callback)](const Call &call) mutable {
            auto result = std::make_shared<Response>();
            cb(std::make_shared<Request>(*call.body), result);
            inprocess::Publisher<Reply> reply(graph, service + "/reply/" + call.client);
            reply.publish(Reply{call.client, call.sequence, std::move(result)});
          });
      return std::make_shared<native::Service<Service>>(graph_, service, nullptr, std::move(subscription));
    }

    // Deferred responses: callback(id, request); the reply is sent by Service::send_response() with
    // a header whose sequence_number is id.
    template <class Service, class Callback>
    auto create_deferred_service(const std::string &name, Callback callback)
    {
      using Request = typename Service::Request;
      using Call = rpc::Envelope<Request>;
      auto service = rpc::name(name);
      auto deferred = std::make_shared<typename native::Service<Service>::Deferred>();
      auto subscription = create_subscription<Call>(service + "/request", 32,
          [deferred, cb = std::move(callback)](const Call &call) mutable {
            int64_t id;
            {
              std::lock_guard<std::mutex> lock(deferred->mutex);
              id = deferred->next++;
              deferred->pending.emplace(id, std::make_pair(call.client, call.sequence));
            }
            cb(id, std::make_shared<Request>(*call.body));
          });
      return std::make_shared<native::Service<Service>>(graph_, service, deferred, std::move(subscription));
    }

    template <class Service>
    auto create_client(const std::string &name)
    {
      return std::make_shared<Client<Service>>(*this, rpc::name(name));
    }
  };

  class Executor
  {
    WaitSet wait_;
    std::atomic<bool> stopped_{false};
    std::mutex mutex_;
    std::vector<std::shared_ptr<Node>> nodes_;

  public:
    void add_node(std::shared_ptr<Node> node)
    {
      if (!node) throw std::invalid_argument("Missing node");
      std::lock_guard<std::mutex> lock(mutex_);
      if (std::find(nodes_.begin(), nodes_.end(), node) != nodes_.end()) return;
      wait_.add(node->wait_set().descriptor());
      nodes_.push_back(std::move(node));
    }

    void remove_node(const std::shared_ptr<Node> &node)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto it = std::find(nodes_.begin(), nodes_.end(), node);
      if (it == nodes_.end()) return;
      checked(epoll_ctl(wait_.descriptor(), EPOLL_CTL_DEL, node->wait_set().descriptor(), nullptr),
              "remove node");
      nodes_.erase(it);
    }

    void cancel()
    {
      stopped_.store(true);
      wait_.notify();
    }

    size_t spin_some()
    {
      size_t count = 0;
      core::dispatch_nodes(mutex_, nodes_, [&](const auto &node) { count += node->spin_some(); });
      return count;
    }

    void spin()
    {
      while (!stopped_.load())
      {
        if (wait_.wait().kind() == WaitResultKind::Error) checked(-1, "epoll_wait");
        wait_.drain();
        if (!stopped_.load()) spin_some();
      }
      stopped_.store(false);
    }
  };
} // namespace lwrcl::native
