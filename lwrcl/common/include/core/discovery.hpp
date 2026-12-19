#pragma once

#include <chrono>
#include "core/graph_event.hpp"
#include "core/node_graph.hpp"

namespace lwrcl::core
{
  // One entity of the ROS graph as LWRCL sees it.
  struct GraphEntry
  {
    std::string kind; // "NN" node, "MP" publisher, "MS" subscription, "SS" service, "SC" client
    std::string node_name;
    std::string node_namespace;
    std::string topic;
    std::string type;
    std::string type_hash;
    QoS qos{10};
    std::array<uint8_t, 16> gid{};
  };

  class NoDiscovery : public NoGraph
  {
  public:
    size_t count_services(const std::string &) const { return 0; }
    size_t count_clients(const std::string &) const { return 0; }
    std::map<std::string, std::vector<std::string>> get_service_names_and_types() const { return {}; }
    std::vector<GraphEntry> lwrcl_graph_entries() const { return {}; }

  protected:
    void start_discovery() {}
    template <class T, class Endpoint>
    void register_endpoint(EndpointKind, const std::string &, const std::shared_ptr<Endpoint> &) {}
    template <class Running>
    void wait_for_discovery(const Event::SharedPtr &, std::chrono::nanoseconds, Running) const {}
  };
} // namespace lwrcl::core
