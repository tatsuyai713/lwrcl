#pragma once

#include "transport/native.hpp"
#include <yaml-cpp/yaml.h>

namespace lwrcl::native
{
  // Optional yaml-cpp dependency. Build a new graph so a configuration error
  // cannot partially change routes on a live graph.
  inline std::shared_ptr<Context> context_from_yaml(const YAML::Node &document)
  {
    const auto config = document["lwrcl"];
    if (!config.IsMap()) throw std::invalid_argument("Missing lwrcl configuration");
    for (const auto &option : config)
    {
      auto key = option.first.as<std::string>();
      if (key != "ipc_directory" && key != "topics")
        throw std::invalid_argument("Unknown Native configuration key: " + key);
    }
    auto context = std::make_shared<Context>(config["ipc_directory"].as<std::string>());
    const auto topics = config["topics"];
    if (!topics) return context;
    if (!topics.IsMap()) throw std::invalid_argument("Expected a topic map");
    for (const auto &entry : topics)
    {
      auto name = entry.first.as<std::string>();
      if (!entry.second.IsMap() || entry.second.size() != 1 || !entry.second["transport"])
        throw std::invalid_argument("Expected exactly one transport for " + name);
      auto transport = entry.second["transport"].as<std::string>();
      Route route;
      if (transport == "auto") route = Route::Auto;
      else if (transport == "inprocess") route = Route::Local;
      else if (transport == "uds") route = Route::Datagram;
      else if (transport == "shm") route = Route::SharedMemory;
      else throw std::invalid_argument("Unknown native transport for " + name);
      context->set_route(name, route);
    }
    return context;
  }
} // namespace lwrcl::native
