#pragma once

#include "core/discovery.hpp"
#include "transport/idl.hpp"

namespace lwrcl::native
{
  template <class Node>
  class Discovery : public core::NodeGraph<Node>, public core::GraphObserver<Node>
  {
    using core::GraphObserver<Node>::owner;
    using core::NodeGraph<Node>::graph_node_;

  public:
    size_t count_publishers(const std::string &topic_name) const
    {
      return count_endpoints(core::EndpointKind::Publisher, owner().resolve(topic_name));
    }
    size_t count_subscribers(const std::string &topic_name) const
    {
      return count_endpoints(core::EndpointKind::Subscription, owner().resolve(topic_name));
    }
    size_t count_services(const std::string &service_name) const
    {
      return graph_node_.graph().count(core::EndpointKind::Service, owner().lwrcl_resolve_name(service_name, true));
    }
    size_t count_clients(const std::string &service_name) const
    {
      return graph_node_.graph().count(core::EndpointKind::Client, owner().lwrcl_resolve_name(service_name, true));
    }
    std::map<std::string, std::vector<std::string>> get_service_names_and_types() const
    {
      std::map<std::string, std::set<std::string>> found;
      for (const auto &e : graph_node_.graph().endpoints())
        if (e.kind == core::EndpointKind::Service || e.kind == core::EndpointKind::Client) found[e.topic].insert(e.type);
      std::map<std::string, std::vector<std::string>> out;
      for (const auto &kv : found) out[kv.first].assign(kv.second.begin(), kv.second.end());
      return out;
    }

    std::vector<core::GraphEntry> lwrcl_graph_entries() const
    {
      std::vector<core::GraphEntry> out;
      auto snapshot = graph_node_.graph().snapshot();
      for (const auto &fqn : snapshot.names)
      {
        core::GraphEntry g;
        g.kind = "NN";
        split_fully_qualified_name(fqn, g.node_namespace, g.node_name);
        out.push_back(std::move(g));
      }
      for (const auto &e : snapshot.endpoints)
      {
        core::GraphEntry g;
        switch (e.kind)
        {
        case core::EndpointKind::Publisher: g.kind = "MP"; break;
        case core::EndpointKind::Subscription: g.kind = "MS"; break;
        case core::EndpointKind::Service: g.kind = "SS"; break;
        case core::EndpointKind::Client: g.kind = "SC"; break;
        }
        split_fully_qualified_name(e.node, g.node_namespace, g.node_name);
        g.topic = e.topic;
        g.type = e.type;
        out.push_back(std::move(g));
      }
      return out;
    }

  protected:
    void start_discovery()
    {
      const auto *ipc = Node::context(owner().domain_, owner().enclave_)->domain();
      this->start_graph("native", owner().domain_, ipc ? ipc->directory() : "");
    }

    template <class T, class Endpoint>
    void register_endpoint(core::EndpointKind kind, const std::string &topic, const std::shared_ptr<Endpoint> &endpoint)
    {
      this->template record_endpoint<T>(kind, topic, endpoint, native::channel<T>(topic));
    }

  private:
    static void split_fully_qualified_name(const std::string &fqn, std::string &ns, std::string &name)
    {
      const auto slash = fqn.rfind('/');
      if (slash == std::string::npos)
      {
        ns = "/";
        name = fqn;
        return;
      }
      ns = slash == 0 ? "/" : fqn.substr(0, slash);
      name = fqn.substr(slash + 1);
    }

    size_t count_endpoints(core::EndpointKind kind, const std::string &topic) const
    {
      size_t count = 0;
      std::vector<std::string> channels;
      graph_node_.graph().for_each_endpoint([&](const core::LocalGraph::Endpoint &e) {
        if (e.topic != topic) return;
        if (e.kind == kind) ++count;
        if (!e.channel.empty() && std::find(channels.begin(), channels.end(), e.channel) == channels.end())
          channels.push_back(e.channel);
      });
      // Other processes: their sockets in the IPC directory, for the types used here. The scan is
      // cached per key until the directory changes, at most native::peer_count_ttl.
      try
      {
        if (const auto *domain = Node::context(owner().domain_, owner().enclave_)->domain())
        {
          for (const auto &channel : channels)
          {
            const auto key = kind == core::EndpointKind::Publisher ? "writer:" + channel : channel;
            native::PeerCountCache *cache = nullptr;
            {
              std::lock_guard<std::mutex> lock(peer_counts_mutex_);
              auto &slot = peer_counts_[key];
              if (!slot) slot = std::make_unique<native::PeerCountCache>();
              cache = slot.get();
            }
            count += domain->live_peer_count(key, *cache);
          }
        }
      }
      catch (const std::exception &)
      {
      }
      return std::max(count, graph_node_.graph().count(kind, topic));
    }

    mutable std::mutex peer_counts_mutex_;
    mutable std::map<std::string, std::unique_ptr<native::PeerCountCache>> peer_counts_;
  };
} // namespace lwrcl::native
