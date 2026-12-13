#pragma once

#include "transport/inprocess.hpp"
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

  template <class Service>
  class Client
  {
    using Request = typename Service::Request;
    using Response = typename Service::Response;
    using Call = rpc::Envelope<Request>;
    using Reply = rpc::Envelope<Response>;
    using Promise = std::promise<std::shared_ptr<Response>>;
    struct Pending
    {
      std::mutex mutex;
      std::map<uint64_t, Promise> calls;
    };
    const std::string id_ = unique_id();
    std::atomic<uint64_t> next_{0};
    std::shared_ptr<Pending> pending_ = std::make_shared<Pending>();
    std::shared_ptr<inprocess::Publisher<Call>> writer_;

  public:
    using SharedPtr = std::shared_ptr<Client<Service>>;
    using SharedFuture = std::shared_future<std::shared_ptr<Response>>;

    Client(inprocess::Node &node, const std::string &service)
        : writer_(node.create_publisher<Call>(service + "/request", 32))
    {
      node.create_subscription<Reply>(service + "/reply/" + id_, 32,
          [weak = std::weak_ptr<Pending>(pending_), id = id_](const Reply &reply) {
            auto state = weak.lock();
            if (!state || reply.client != id) return;
            std::lock_guard<std::mutex> lock(state->mutex);
            auto it = state->calls.find(reply.sequence);
            if (it == state->calls.end()) return;
            it->second.set_value(std::make_shared<Response>(*reply.body));
            state->calls.erase(it);
          });
    }

    bool wait_for_service(std::chrono::nanoseconds timeout) const
    {
      auto start = std::chrono::steady_clock::now();
      do
      {
        if (writer_->get_subscription_count() == 1) return true;
        if (timeout.count() >= 0 && std::chrono::steady_clock::now() - start >= timeout) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      } while (true);
    }

    SharedFuture async_send_request(std::shared_ptr<Request> request)
    {
      if (!request) throw std::invalid_argument("Missing RPC request");
      if (writer_->get_subscription_count() != 1)
        throw std::runtime_error("Expected exactly one service server");
      auto sequence = ++next_;
      Promise promise;
      auto future = promise.get_future().share();
      {
        std::lock_guard<std::mutex> lock(pending_->mutex);
        if (pending_->calls.size() >= 32) throw std::runtime_error("Too many outstanding requests");
        pending_->calls.emplace(sequence, std::move(promise));
      }
      try
      {
        writer_->publish(Call{id_, sequence, std::move(request)});
      }
      catch (...)
      {
        std::lock_guard<std::mutex> lock(pending_->mutex);
        pending_->calls.erase(sequence);
        throw;
      }
      return future;
    }

    size_t prune_pending_requests()
    {
      std::lock_guard<std::mutex> lock(pending_->mutex);
      auto n = pending_->calls.size();
      pending_->calls.clear();
      return n;
    }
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
      return create_subscription<Call>(service + "/request", 32,
          [graph = graph_, service, cb = std::move(callback)](const Call &call) mutable {
            auto result = std::make_shared<Response>();
            cb(std::make_shared<Request>(*call.body), result);
            inprocess::Publisher<Reply> reply(graph, service + "/reply/" + call.client);
            reply.publish(Reply{call.client, call.sequence, std::move(result)});
          });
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
