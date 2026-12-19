#pragma once

// The part of the ROS graph that this process knows without discovery: every node, publisher and
// subscription created here. Backends with discovery data (Zenoh liveliness, Native IPC directory)
// add remote entities on top; the others answer graph queries from this registry alone.

#include <algorithm>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <typeinfo>
#include <vector>

#if defined(__GNUC__) || defined(__clang__)
#include <cxxabi.h>
#include <cstdlib>
#endif

#include "core/publisher_types.hpp"

namespace lwrcl::core
{
  // "pkg/msg/Name" for a generated message class pkg::msg::Name (any backend's generator).
  inline std::string ros_type_name_from_cpp(std::string name)
  {
    // Strip generator namespaces such as dds_ and the trailing underscore of DDS type names.
    const std::string dds = "::dds_::";
    for (auto pos = name.find(dds); pos != std::string::npos; pos = name.find(dds))
    {
      name.replace(pos, dds.size(), "::");
      if (!name.empty() && name.back() == '_') name.pop_back();
    }
    std::string out;
    for (size_t i = 0; i < name.size(); ++i)
    {
      if (name[i] == ':' && i + 1 < name.size() && name[i + 1] == ':')
      {
        out += '/';
        ++i;
      }
      else
      {
        out += name[i];
      }
    }
    return out;
  }

  template <typename T>
  std::string ros_type_name()
  {
    const char *raw = typeid(T).name();
#if defined(__GNUC__) || defined(__clang__)
    int status = 0;
    char *demangled = abi::__cxa_demangle(raw, nullptr, nullptr, &status);
    if (status == 0 && demangled != nullptr)
    {
      std::string name(demangled);
      std::free(demangled);
      return ros_type_name_from_cpp(name);
    }
    std::free(demangled);
#endif
    return raw;
  }

  enum class EndpointKind
  {
    Publisher,
    Subscription,
    Service,
    Client
  };

  class LocalGraph
  {
  public:
    struct Endpoint
    {
      EndpointKind kind;
      std::string node;  // fully qualified node name
      std::string topic; // fully qualified topic or service name
      std::string type;  // pkg/msg/Name
      std::string channel; // transport key (Native IPC), or empty
      std::weak_ptr<const void> alive;
      std::weak_ptr<IPublisher> publisher; // matched-subscriber count, when known
    };

    // Never destroyed: a node that outlives main() (a namespace-scope node, as in the rclcpp
    // examples) unregisters from its destructor after function-local statics are gone.
    static LocalGraph &instance()
    {
      static LocalGraph *const graph = new LocalGraph();
      return *graph;
    }

    void add_node(const void *id, const std::string &fully_qualified_name)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      nodes_[id] = fully_qualified_name;
    }

    void remove_node(const void *id)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      nodes_.erase(id);
    }

    void add_endpoint(Endpoint endpoint)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      endpoints_.erase(std::remove_if(endpoints_.begin(), endpoints_.end(),
                                      [](const Endpoint &e) { return e.alive.expired(); }),
                       endpoints_.end());
      endpoints_.push_back(std::move(endpoint));
    }

    std::vector<Endpoint> endpoints() const
    {
      std::lock_guard<std::mutex> lock(mutex_);
      std::vector<Endpoint> result;
      for (const auto &e : endpoints_)
      {
        if (!e.alive.expired()) result.push_back(e);
      }
      return result;
    }

    // Calls f(endpoint) for each live endpoint, under the registry lock and without copying.
    // f must not call back into the registry.
    template <class F>
    void for_each_endpoint(F &&f) const
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto &e : endpoints_)
      {
        if (!e.alive.expired()) f(e);
      }
    }

    std::vector<std::string> node_names() const
    {
      std::set<std::string> names;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto &kv : nodes_) names.insert(kv.second);
        for (const auto &e : endpoints_)
        {
          if (!e.alive.expired()) names.insert(e.node);
        }
      }
      return std::vector<std::string>(names.begin(), names.end());
    }

    size_t count(EndpointKind kind, const std::string &topic) const
    {
      size_t n = 0;
      for (const auto &e : endpoints())
      {
        if (e.kind == kind && e.topic == topic) ++n;
      }
      return n;
    }

    // Subscriptions on topic: the local ones, or the largest matched count of a local publisher on
    // the topic when the middleware reports matches (it also sees remote subscriptions).
    size_t count_subscribers_best_effort(const std::string &topic) const
    {
      size_t local = 0;
      size_t matched = 0;
      for (const auto &e : endpoints())
      {
        if (e.topic != topic) continue;
        if (e.kind == EndpointKind::Subscription) ++local;
        if (e.kind == EndpointKind::Publisher)
        {
          if (auto pub = e.publisher.lock())
          {
            const auto n = pub->get_subscriber_count();
            if (n > 0 && static_cast<size_t>(n) > matched) matched = static_cast<size_t>(n);
          }
        }
      }
      return std::max(local, matched);
    }

    std::map<std::string, std::vector<std::string>> topic_names_and_types() const
    {
      std::map<std::string, std::set<std::string>> found;
      for (const auto &e : endpoints())
      {
        if (e.kind == EndpointKind::Publisher || e.kind == EndpointKind::Subscription) found[e.topic].insert(e.type);
      }
      std::map<std::string, std::vector<std::string>> result;
      for (const auto &kv : found) result[kv.first] = std::vector<std::string>(kv.second.begin(), kv.second.end());
      return result;
    }

  private:
    mutable std::mutex mutex_;
    std::map<const void *, std::string> nodes_;
    std::vector<Endpoint> endpoints_;
  };

  // Registers a node for get_node_names() for as long as it lives.
  class LocalGraphNode
  {
  public:
    explicit LocalGraphNode(const std::string &fully_qualified_name)
    {
      LocalGraph::instance().add_node(this, fully_qualified_name);
    }
    LocalGraphNode(const LocalGraphNode &) = delete;
    LocalGraphNode &operator=(const LocalGraphNode &) = delete;
    ~LocalGraphNode() { LocalGraph::instance().remove_node(this); }
  };

  // "/ns/name" from a node namespace ("/", "/ns" or "/ns/") and name.
  inline std::string fully_qualified_node_name(const std::string &ns, const std::string &name)
  {
    if (ns.empty() || ns == "/") return "/" + name;
    std::string out = ns.front() == '/' ? ns : "/" + ns;
    if (out.back() != '/') out += '/';
    return out + name;
  }
} // namespace lwrcl::core
