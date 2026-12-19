// rclcpp_components::ComponentManager.
//
// Supported as in rclcpp: get_component_resources() reads the ament index entries that
// rclcpp_components_register_nodes() installs (<prefix>/share/ament_index/resource_index/
// <resource_index>/<package>, prefixes from AMENT_PREFIX_PATH), create_component_factory()
// loads the library (dlopen) and returns the factory that RCLCPP_COMPONENTS_REGISTER_NODE
// registered for the class, and set_executor(). Static composition (NodeFactoryTemplate, or a
// component class constructed directly from NodeOptions) works the same.
//
// Not supported: the ~/_container/load_node, unload_node and list_nodes services (the
// composition_interfaces types are not part of the LWRCL message set), so `ros2 component load`
// cannot reach an LWRCL container. Load components in code instead:
//   auto resources = manager->get_component_resources("my_package");
//   auto factory = manager->create_component_factory(resources.front());
//   auto wrapper = factory->create_node_instance(rclcpp::NodeOptions());
//   executor->add_node(wrapper.get_node_base_interface());
#pragma once

#include <dlfcn.h>

#include <cstdlib>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/executors.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace rclcpp_components
{
  class ComponentManagerException : public std::runtime_error
  {
  public:
    explicit ComponentManagerException(const std::string &error_desc) : std::runtime_error(error_desc) {}
  };

  class ComponentManager : public rclcpp::Node
  {
  public:
    using ComponentResource = std::pair<std::string, std::string>;

    ComponentManager(std::weak_ptr<rclcpp::Executor> executor = std::weak_ptr<rclcpp::executors::MultiThreadedExecutor>(),
                     std::string node_name = "ComponentManager",
                     const rclcpp::NodeOptions &node_options = rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false))
      : rclcpp::Node(std::move(node_name), node_options), executor_(std::move(executor)) {}

    // Loaded libraries stay mapped (component instances may outlive the manager).
    virtual ~ComponentManager() = default;

    virtual std::vector<ComponentResource> get_component_resources(const std::string &package_name,
                                                                   const std::string &resource_index = "rclcpp_components") const
    {
      const char *env = std::getenv("AMENT_PREFIX_PATH");
      std::string prefixes = env ? env : "";
      size_t start = 0;
      while (start <= prefixes.size())
      {
        size_t end = prefixes.find(':', start);
        if (end == std::string::npos) end = prefixes.size();
        const std::string prefix = prefixes.substr(start, end - start);
        start = end + 1;
        if (prefix.empty()) continue;
        std::ifstream file(prefix + "/share/ament_index/resource_index/" + resource_index + "/" + package_name);
        if (!file) continue;
        std::vector<ComponentResource> resources;
        std::string line;
        while (std::getline(file, line))
        {
          if (line.empty()) continue;
          const size_t sep = line.find(';');
          if (sep == std::string::npos) throw ComponentManagerException("Invalid resource entry");
          std::string library = line.substr(sep + 1);
          if (library.empty() || library[0] != '/') library = prefix + "/" + library;
          resources.emplace_back(line.substr(0, sep), library);
        }
        return resources;
      }
      throw ComponentManagerException("Could not find requested resource in ament index");
    }

    virtual std::shared_ptr<NodeFactory> create_component_factory(const ComponentResource &resource)
    {
      void *handle = ::dlopen(resource.second.c_str(), RTLD_NOW | RTLD_GLOBAL);
      if (!handle)
      {
        const char *error = ::dlerror();
        throw ComponentManagerException("Failed to load library: " + std::string(error ? error : resource.second));
      }
      libraries_.push_back(handle);
      if (auto factory = detail::factory_registry().make(resource.first)) return factory;
      // The library kept its own table (the program does not export the shared one).
      if (void *symbol = ::dlsym(handle, "lwrcl_rclcpp_components_registry"))
      {
        auto get = reinterpret_cast<void *(*)()>(symbol);
        if (auto factory = static_cast<detail::FactoryRegistry *>(get())->make(resource.first)) return factory;
      }
      return nullptr;
    }

    virtual void set_executor(const std::weak_ptr<rclcpp::Executor> executor) { executor_ = executor; }

  protected:
    std::weak_ptr<rclcpp::Executor> executor_;

  private:
    std::vector<void *> libraries_;
  };
} // namespace rclcpp_components
