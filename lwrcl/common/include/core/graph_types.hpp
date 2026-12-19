#pragma once

#include <string>

namespace lwrcl::core
{
  enum class EndpointKind
  {
    Publisher,
    Subscription,
    Service,
    Client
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
