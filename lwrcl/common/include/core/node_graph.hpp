#pragma once

#include <cstddef>
#include <map>
#include <memory>
#include <string>
#include <vector>
#include "core/features.hpp"
#include "core/graph_types.hpp"

namespace lwrcl::core
{
  // Empty base for profiles without discovery.
  class NoGraph
  {
  public:
    size_t count_publishers(const std::string &) const { return 0; }
    size_t count_subscribers(const std::string &) const { return 0; }
    std::map<std::string, std::vector<std::string>> get_topic_names_and_types() const { return {}; }
    std::vector<std::string> get_node_names() const { return {}; }

  protected:
    void start_graph(const char *, int) {}
    void stop_graph() {}
    template <class T, class Endpoint>
    void record_endpoint(EndpointKind, const std::string &, const std::shared_ptr<Endpoint> &) {}
  };
}

#if LWRCL_HAS_GRAPH_DISCOVERY && !defined(LWRCL_ZENOH_PICO)
#include "core/graph.hpp"
#else
namespace lwrcl::core
{
  template <class Node>
  class NodeGraph : public NoGraph {};
}
#endif
