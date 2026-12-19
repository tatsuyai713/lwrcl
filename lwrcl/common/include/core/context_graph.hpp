#pragma once

#include <cstddef>
#include <string>

namespace lwrcl
{
  namespace detail
  {
    // What a node takes from NodeOptions::context() (filled in when the option is set, see
    // core/node_options.inc and rclcpp/context.hpp): whether the context is one of the program's own
    // (not the default context), whether it was initialized, its domain id and the enclave its
    // init() arguments named ("--ros-args --enclave <name>"; empty: none). Plain data, so the
    // library needs no rclcpp::Context to read it.
    struct ContextGraph
    {
      bool own = false;
      bool valid = true;
      std::size_t domain_id = 0;
      std::string enclave;
    };
  } // namespace detail
} // namespace lwrcl
