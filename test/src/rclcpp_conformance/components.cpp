// rclcpp_components (workstream N): RCLCPP_COMPONENTS_REGISTER_NODE, NodeFactory,
// NodeFactoryTemplate, NodeInstanceWrapper, static composition into an executor and the
// ComponentManager's ament index lookup. Loading a component library (dlopen) needs a separate
// shared library and is covered by the LWRCL gtest test_components instead.
// conformance-libs-rclcpp: -lcomponent_manager -lclass_loader -lconsole_bridge -lament_index_cpp -lcomposition_interfaces__rosidl_typesupport_cpp
#include "conformance.hpp"

#include <unistd.h>

#include <atomic>
#include <cstdlib>
#include <fstream>
#include <thread>

#include "rclcpp_components/component_manager.hpp"
#include "rclcpp_components/node_factory.hpp"
#include "rclcpp_components/node_factory_template.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "std_msgs/msg/int32.hpp"

using namespace std::chrono_literals;
using Int32 = std_msgs::msg::Int32;

namespace demo
{
  std::atomic<int> received{0};
  std::string topic_name;

  class Talker : public rclcpp::Node
  {
  public:
    explicit Talker(const rclcpp::NodeOptions &options) : Node("comp_talker", options)
    {
      pub_ = create_publisher<Int32>(topic_name, 10);
      timer_ = create_wall_timer(20ms, [this] { pub_->publish(Int32()); });
    }

  private:
    rclcpp::Publisher<Int32>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
  };

  class Listener : public rclcpp::Node
  {
  public:
    explicit Listener(const rclcpp::NodeOptions &options) : Node("comp_listener", options)
    {
      sub_ = create_subscription<Int32>(topic_name, 10, [](Int32::ConstSharedPtr) { ++received; });
    }

  private:
    rclcpp::Subscription<Int32>::SharedPtr sub_;
  };
} // namespace demo

RCLCPP_COMPONENTS_REGISTER_NODE(demo::Talker)
RCLCPP_COMPONENTS_REGISTER_NODE(demo::Listener)

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  const std::string suffix = conformance::unique_suffix();
  demo::topic_name = "/comp_topic_" + suffix;

  conformance::section("NodeFactoryTemplate and NodeInstanceWrapper");
  std::vector<rclcpp_components::NodeInstanceWrapper> wrappers;
  {
    std::shared_ptr<rclcpp_components::NodeFactory> talker_factory = std::make_shared<rclcpp_components::NodeFactoryTemplate<demo::Talker>>();
    std::shared_ptr<rclcpp_components::NodeFactory> listener_factory = std::make_shared<rclcpp_components::NodeFactoryTemplate<demo::Listener>>();
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=/comp_" + suffix});
    wrappers.push_back(talker_factory->create_node_instance(options));
    wrappers.push_back(listener_factory->create_node_instance(options));
  }  // the wrappers keep the nodes after the factories are gone
  CHECK(wrappers[0].get_node_instance() != nullptr);
  auto talker_base = wrappers[0].get_node_base_interface();
  auto listener_base = wrappers[1].get_node_base_interface();
  CHECK(talker_base->get_name() == std::string("comp_talker"));
  CHECK(talker_base->get_namespace() == "/comp_" + suffix);
  CHECK(listener_base->get_fully_qualified_name() == "/comp_" + suffix + "/comp_listener");
  CHECK(std::static_pointer_cast<demo::Talker>(wrappers[0].get_node_instance())->get_name() == std::string("comp_talker"));
  rclcpp_components::NodeInstanceWrapper empty;
  CHECK(empty.get_node_instance() == nullptr);

  conformance::section("static composition in one executor");
  {
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(talker_base);
    exec.add_node(listener_base);
    const auto end = std::chrono::steady_clock::now() + 5s;
    while (demo::received.load() < 3 && std::chrono::steady_clock::now() < end) exec.spin_some(100ms), std::this_thread::sleep_for(5ms);
    CHECK(demo::received.load() >= 3);
    exec.remove_node(talker_base);
    exec.remove_node(listener_base);
  }

  conformance::section("ComponentManager");
  {
    auto exec = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    auto manager = std::make_shared<rclcpp_components::ComponentManager>(exec, "comp_manager_" + suffix);
    CHECK(manager->get_name() == "comp_manager_" + suffix);
    manager->set_executor(exec);

    // An ament index entry, as rclcpp_components_register_nodes() installs it.
    char dir_template[] = "/tmp/lwrcl-comp-XXXXXX";
    const std::string prefix = ::mkdtemp(dir_template);
    const std::string index = prefix + "/share/ament_index/resource_index/rclcpp_components";
    CHECK(std::system(("mkdir -p " + index).c_str()) == 0);
    std::ofstream(index + "/comp_pkg") << "demo::Talker;lib/libcomp_missing.so\ndemo::Listener;/abs/libother.so\n";
    const char *old = std::getenv("AMENT_PREFIX_PATH");
    const std::string saved = old ? old : "";
    ::setenv("AMENT_PREFIX_PATH", (prefix + (saved.empty() ? "" : ":" + saved)).c_str(), 1);

    auto resources = manager->get_component_resources("comp_pkg");
    CHECK(resources.size() == 2);
    if (resources.size() == 2)
    {
      CHECK(resources[0].first == "demo::Talker");
      CHECK(resources[0].second == prefix + "/lib/libcomp_missing.so");
      CHECK(resources[1].first == "demo::Listener");
      CHECK(resources[1].second == "/abs/libother.so");
      CHECK_THROWS(manager->create_component_factory(resources[0]), rclcpp_components::ComponentManagerException);
    }
    CHECK_THROWS(manager->get_component_resources("comp_no_such_pkg_" + suffix), rclcpp_components::ComponentManagerException);

    if (saved.empty()) ::unsetenv("AMENT_PREFIX_PATH");
    else ::setenv("AMENT_PREFIX_PATH", saved.c_str(), 1);
    CHECK(std::system(("rm -rf " + prefix).c_str()) == 0);
  }

  wrappers.clear();
  rclcpp::shutdown();
  return conformance::finish();
}
