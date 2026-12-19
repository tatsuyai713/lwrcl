// RCLCPP_COMPONENTS_REGISTER_NODE(NodeClass), as in rclcpp_components. rclcpp registers the
// factory with class_loader; LWRCL records it in a process-wide table under the class name as
// written ("ns::Class", the name the ament index entries of rclcpp_components_register_nodes
// use). ComponentManager::create_component_factory looks the name up there, after loading the
// component library with dlopen.
#pragma once

#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>

#include "rclcpp_components/node_factory_template.hpp"

namespace rclcpp_components
{
  namespace detail
  {
    struct FactoryRegistry
    {
      std::mutex mutex;
      std::map<std::string, std::function<std::shared_ptr<NodeFactory>()>> factories;

      void add(const std::string &name, std::function<std::shared_ptr<NodeFactory>()> make)
      {
        std::lock_guard<std::mutex> lock(mutex);
        factories[name] = std::move(make);
      }
      std::shared_ptr<NodeFactory> make(const std::string &name)
      {
        std::lock_guard<std::mutex> lock(mutex);
        auto it = factories.find(name);
        return it == factories.end() ? nullptr : it->second();
      }
    };
  } // namespace detail
} // namespace rclcpp_components

// One table per process where the dynamic linker merges it; ComponentManager also looks the
// symbol up in each library it loads, in case the library kept its own copy.
// Keep the entry point visible to dlsym even when every direct call is inlined.
extern "C" [[gnu::used, gnu::visibility("default")]] inline void *lwrcl_rclcpp_components_registry()
{
  static rclcpp_components::detail::FactoryRegistry registry;
  return &registry;
}

namespace rclcpp_components
{
  namespace detail
  {
    inline FactoryRegistry &factory_registry() { return *static_cast<FactoryRegistry *>(lwrcl_rclcpp_components_registry()); }

    template <typename NodeT>
    struct FactoryRegistrar
    {
      explicit FactoryRegistrar(const char *name)
      {
        factory_registry().add(name, [] { return std::make_shared<NodeFactoryTemplate<NodeT>>(); });
      }
    };
  } // namespace detail
} // namespace rclcpp_components

#define LWRCL_COMPONENTS_CONCAT_INNER(a, b) a##b
#define LWRCL_COMPONENTS_CONCAT(a, b) LWRCL_COMPONENTS_CONCAT_INNER(a, b)
#define RCLCPP_COMPONENTS_REGISTER_NODE(NodeClass)                                                  \
  namespace                                                                                         \
  {                                                                                                 \
    const ::rclcpp_components::detail::FactoryRegistrar<NodeClass>                                  \
        LWRCL_COMPONENTS_CONCAT(lwrcl_components_registrar_, __COUNTER__)(#NodeClass);              \
  }
