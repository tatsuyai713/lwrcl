// Node interfaces, the free functions that take them, sub-nodes, name resolution and remapping,
// NodeOptions builders and the name exceptions (workstream N).
#include "conformance.hpp"

#include "rclcpp/create_timer.hpp"
#include "rclcpp/node_interfaces/node_interfaces.hpp"

#include <atomic>
#include <set>

#include "std_msgs/msg/int32.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;
using Int32 = std_msgs::msg::Int32;

// The kind of class a component or a tf2-style library writes: it only takes node interfaces.
class InterfaceUser
{
public:
  InterfaceUser(rclcpp::node_interfaces::NodeBaseInterface::SharedPtr base,
                rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics,
                rclcpp::node_interfaces::NodeTimersInterface::SharedPtr timers,
                rclcpp::node_interfaces::NodeClockInterface::SharedPtr clock,
                rclcpp::node_interfaces::NodeLoggingInterface::SharedPtr logging)
  {
    publisher_ = rclcpp::create_publisher<Int32>(topics, "iface_topic" , rclcpp::QoS(10));
    subscription_ = rclcpp::create_subscription<Int32>(topics, "iface_topic", rclcpp::QoS(10),
                                                       [this](Int32::ConstSharedPtr msg) { received_ = msg->data; });
    timer_ = rclcpp::create_timer(base, timers, clock->get_clock(), rclcpp::Duration(0, 20000000), [this]() {
      Int32 m;
      m.data = 42;
      publisher_->publish(m);
      ++ticks_;
    });
    RCLCPP_INFO(logging->get_logger(), "interface user on %s", base->get_fully_qualified_name());
  }
  std::atomic<int> received_{0};
  std::atomic<int> ticks_{0};

private:
  rclcpp::Publisher<Int32>::SharedPtr publisher_;
  rclcpp::Subscription<Int32>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  const char *args[] = {"prog", "--ros-args", "-r", "global_from:=global_to"};
  (void)argc;
  (void)argv;
  rclcpp::init(4, args);
  const std::string suffix = conformance::unique_suffix();

  conformance::section("base / clock / logging interfaces");
  auto node = std::make_shared<rclcpp::Node>("ni_node_" + suffix, "/ni_ns");
  auto base = node->get_node_base_interface();
  CHECK(std::string(base->get_name()) == "ni_node_" + suffix);
  CHECK(std::string(base->get_namespace()) == "/ni_ns");
  CHECK(std::string(base->get_fully_qualified_name()) == "/ni_ns/ni_node_" + suffix);
  CHECK(base->get_default_callback_group() != nullptr);
  CHECK(base->get_default_callback_group() == base->get_default_callback_group());
  auto group = base->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  CHECK(base->callback_group_in_node(group));
  int groups = 0;
  base->for_each_callback_group([&](rclcpp::CallbackGroup::SharedPtr) { ++groups; });
  CHECK(groups >= 2);
  CHECK(base->get_use_intra_process_default() == false);
  CHECK(base->resolve_topic_or_service_name("chatter", false) == "/ni_ns/chatter");
  CHECK(base->resolve_topic_or_service_name("~/private", false) == "/ni_ns/ni_node_" + suffix + "/private");
  CHECK(base->resolve_topic_or_service_name("svc", true) == "/ni_ns/svc");
  CHECK(node->get_node_clock_interface()->get_clock() == node->get_clock());
  CHECK(node->get_node_clock_interface()->get_clock()->get_clock_type() == RCL_ROS_TIME);
  CHECK(std::string(node->get_node_logging_interface()->get_logger_name()) == "ni_ns.ni_node_" + suffix);
  CHECK(node->get_node_topics_interface()->resolve_topic_name("t") == "/ni_ns/t");
  CHECK(node->get_node_services_interface()->resolve_service_name("s") == "/ni_ns/s");
  CHECK(node->get_node_topics_interface()->get_node_base_interface() != nullptr);
  CHECK(node->get_node_time_source_interface() != nullptr);
  CHECK(node->get_node_waitables_interface() != nullptr);
  CHECK(node->get_node_type_descriptions_interface() != nullptr);
  CHECK(rclcpp::node_interfaces::get_node_base_interface(node) != nullptr);
  CHECK(std::string(rclcpp::node_interfaces::get_node_base_interface(*node)->get_name()) == "ni_node_" + suffix);

  conformance::section("parameters interface");
  auto params = node->get_node_parameters_interface();
  CHECK(!params->has_parameter("ni_p"));
  node->declare_parameter("ni_p", 3);
  CHECK(params->has_parameter("ni_p"));
  CHECK(params->get_parameter("ni_p").as_int() == 3);
  CHECK(params->set_parameters_atomically({rclcpp::Parameter("ni_p", 5)}).successful);
  CHECK(node->get_parameter("ni_p").as_int() == 5);
  bool called = false;
  auto handle = params->add_on_set_parameters_callback([&](const std::vector<rclcpp::Parameter> &) {
    called = true;
    rcl_interfaces::msg::SetParametersResult r;
    r.successful = true;
    return r;
  });
  node->set_parameter(rclcpp::Parameter("ni_p", 6));
  CHECK(called);
  params->remove_on_set_parameters_callback(handle.get());

  conformance::section("timers / topics through interfaces, spin(base)");
  InterfaceUser user(node->get_node_base_interface(), node->get_node_topics_interface(),
                     node->get_node_timers_interface(), node->get_node_clock_interface(),
                     node->get_node_logging_interface());
  CHECK(conformance::spin_until(node, [&] { return user.received_ == 42; }));
  std::atomic<int> wall_ticks{0};
  auto wall = rclcpp::create_wall_timer(10ms, [&] { ++wall_ticks; }, nullptr, base.get(),
                                        node->get_node_timers_interface().get());
  auto steady = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  std::atomic<int> clock_ticks{0};
  auto clocked = rclcpp::create_timer(node, steady, rclcpp::Duration(0, 10000000), [&] { ++clock_ticks; });
  CHECK(conformance::spin_until(node, [&] { return wall_ticks > 1 && clock_ticks > 1; }));
  std::atomic<int> off_ticks{0};
  auto off = rclcpp::create_timer(node, steady, rclcpp::Duration(0, 5000000), [&] { ++off_ticks; }, nullptr, false);
  CHECK(off->is_canceled());
  rclcpp::spin_some(node->get_node_base_interface());
  CHECK(off_ticks == 0);
  CHECK_THROWS(rclcpp::create_wall_timer(-1ms, [] {}, nullptr, base.get(), node->get_node_timers_interface().get()),
               std::invalid_argument);

  conformance::section("service / client free functions");
  auto service = rclcpp::create_service<std_srvs::srv::Trigger>(
      node->get_node_base_interface(), node->get_node_services_interface(), "ni_trigger",
      [](const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        res->success = true;
      },
      rclcpp::ServicesQoS(), nullptr);
  auto client = rclcpp::create_client<std_srvs::srv::Trigger>(
      node->get_node_base_interface(), node->get_node_graph_interface(), node->get_node_services_interface(),
      "ni_trigger", rclcpp::ServicesQoS(), nullptr);
  CHECK(service != nullptr);
  CHECK(client->wait_for_service(3s));

  conformance::section("NodeInterfaces<...>");
  rclcpp::node_interfaces::NodeInterfaces<rclcpp::node_interfaces::NodeBaseInterface,
                                          rclcpp::node_interfaces::NodeClockInterface>
      ifaces(*node);
  CHECK(std::string(ifaces.get_node_base_interface()->get_name()) == "ni_node_" + suffix);
  CHECK(ifaces.get<rclcpp::node_interfaces::NodeClockInterface>()->get_clock() == node->get_clock());

  conformance::section("sub-nodes");
  auto sub = node->create_sub_node("sub_a");
  CHECK(sub->get_sub_namespace() == "sub_a");
  CHECK(sub->get_effective_namespace() == "/ni_ns/sub_a");
  CHECK(std::string(sub->get_namespace()) == "/ni_ns");
  CHECK(std::string(sub->get_name()) == "ni_node_" + suffix);
  CHECK(node->get_effective_namespace() == "/ni_ns");
  CHECK(node->get_sub_namespace().empty());
  auto subsub = sub->create_sub_node("b");
  CHECK(subsub->get_sub_namespace() == "sub_a/b");
  CHECK(subsub->get_effective_namespace() == "/ni_ns/sub_a/b");
  CHECK_THROWS(node->create_sub_node("/abs"), rclcpp::exceptions::NameValidationError);
  auto sub_pub = sub->create_publisher<Int32>("sub_topic", 10);
  CHECK(std::string(sub_pub->get_topic_name()) == "/ni_ns/sub_a/sub_topic");
  std::atomic<int> sub_received{0};
  auto sub_sub = sub->create_subscription<Int32>("sub_topic", 10, [&](Int32::ConstSharedPtr m) { sub_received = m->data; });
  auto sub_abs = sub->create_publisher<Int32>("/abs_topic", 10);
  CHECK(std::string(sub_abs->get_topic_name()) == "/abs_topic");
  // The parent spins the sub-node's subscription.
  CHECK(conformance::spin_until(node, [&] {
    Int32 m;
    m.data = 7;
    sub_pub->publish(m);
    return sub_received == 7;
  }));

  conformance::section("remapping (NodeOptions::arguments, rclcpp::init)");
  auto remapped = std::make_shared<rclcpp::Node>(
      "orig_name", "/orig_ns",
      rclcpp::NodeOptions().arguments({"--ros-args", "-r", "__node:=new_name_" + suffix, "-r", "__ns:=/new_ns", "-r",
                                       "from_topic:=to_topic"}));
  CHECK(std::string(remapped->get_name()) == "new_name_" + suffix);
  CHECK(std::string(remapped->get_namespace()) == "/new_ns");
  auto remapped_pub = remapped->create_publisher<Int32>("from_topic", 10);
  CHECK(std::string(remapped_pub->get_topic_name()) == "/new_ns/to_topic");
  auto global_pub = remapped->create_publisher<Int32>("global_from", 10);
  CHECK(std::string(global_pub->get_topic_name()) == "/new_ns/global_to");
  auto no_global = std::make_shared<rclcpp::Node>("no_global_" + suffix,
                                                  rclcpp::NodeOptions().use_global_arguments(false));
  auto no_global_pub = no_global->create_publisher<Int32>("global_from", 10);
  CHECK(std::string(no_global_pub->get_topic_name()) == "/global_from");
  auto private_pub = remapped->create_publisher<Int32>("~/priv", 10);
  CHECK(std::string(private_pub->get_topic_name()) == "/new_ns/new_name_" + suffix + "/priv");
  auto subst_pub = remapped->create_publisher<Int32>("{node}/data", 10);
  CHECK(std::string(subst_pub->get_topic_name()) == "/new_ns/new_name_" + suffix + "/data");
  CHECK(rclcpp::expand_topic_or_service_name("~/x", "n", "/ns") == "/ns/n/x");
  CHECK(rclcpp::expand_topic_or_service_name("x", "n", "/") == "/x");
  CHECK_THROWS(std::make_shared<rclcpp::Node>("bad_args_" + suffix,
                                              rclcpp::NodeOptions().arguments({"--ros-args", "--not-a-ros-flag"})),
               rclcpp::exceptions::UnknownROSArgsError);

  conformance::section("NodeOptions builders");
  rclcpp::NodeOptions options;
  CHECK(options.arguments().empty());
  CHECK(options.use_global_arguments());
  CHECK(options.enable_rosout());
  CHECK(!options.enable_topic_statistics());
  CHECK(options.start_parameter_services());
  CHECK(options.start_parameter_event_publisher());
  CHECK(options.clock_type() == RCL_ROS_TIME);
  CHECK(options.use_clock_thread());
  CHECK(!options.use_intra_process_comms());
  CHECK(options.clock_qos().depth() == rclcpp::ClockQoS().depth());
  CHECK(options.rosout_qos().durability() == rclcpp::DurabilityPolicy::TransientLocal);
  options.arguments({"a"}).use_global_arguments(false).enable_rosout(false).enable_topic_statistics(true)
      .clock_type(RCL_STEADY_TIME).clock_qos(rclcpp::QoS(3)).use_clock_thread(false).rosout_qos(rclcpp::QoS(4))
      .use_intra_process_comms(true).start_parameter_services(false).start_parameter_event_publisher(false)
      .enable_logger_service(true);
  CHECK(options.arguments().size() == 1);
  CHECK(!options.use_global_arguments());
  CHECK(!options.enable_rosout());
  CHECK(options.enable_topic_statistics());
  CHECK(options.clock_type() == RCL_STEADY_TIME);
  CHECK(options.clock_qos().depth() == 3);
  CHECK(!options.use_clock_thread());
  CHECK(options.rosout_qos().depth() == 4);
  CHECK(options.enable_logger_service());
  auto steady_node = std::make_shared<rclcpp::Node>("steady_" + suffix, rclcpp::NodeOptions().clock_type(RCL_STEADY_TIME));
  CHECK(steady_node->get_clock()->get_clock_type() == RCL_STEADY_TIME);

  conformance::section("name exceptions");
  CHECK_THROWS(std::make_shared<rclcpp::Node>("bad-name"), rclcpp::exceptions::InvalidNodeNameError);
  CHECK_THROWS(std::make_shared<rclcpp::Node>("1node"), rclcpp::exceptions::InvalidNodeNameError);
  CHECK_THROWS(std::make_shared<rclcpp::Node>(""), rclcpp::exceptions::InvalidNodeNameError);
  CHECK_THROWS(std::make_shared<rclcpp::Node>("ok_name", "/bad//ns"), rclcpp::exceptions::InvalidNamespaceError);
  CHECK_THROWS(std::make_shared<rclcpp::Node>("ok_name", "/ns/"), rclcpp::exceptions::InvalidNamespaceError);
  CHECK_THROWS(std::make_shared<rclcpp::Node>("ok_name", "/1ns"), rclcpp::exceptions::InvalidNamespaceError);
  auto relative_ns = std::make_shared<rclcpp::Node>("rel_" + suffix, "relative");
  CHECK(std::string(relative_ns->get_namespace()) == "/relative");
  CHECK_THROWS(node->create_publisher<Int32>("bad topic", 10), rclcpp::exceptions::InvalidTopicNameError);
  CHECK_THROWS(node->create_publisher<Int32>("trailing/", 10), rclcpp::exceptions::InvalidTopicNameError);
  CHECK_THROWS(node->create_publisher<Int32>("a//b", 10), rclcpp::exceptions::InvalidTopicNameError);
  CHECK_THROWS(node->create_publisher<Int32>("1topic", 10), rclcpp::exceptions::InvalidTopicNameError);
  CHECK_THROWS(node->create_service<std_srvs::srv::Trigger>(
                   "bad service",
                   [](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                      std::shared_ptr<std_srvs::srv::Trigger::Response>) {}),
               rclcpp::exceptions::InvalidServiceNameError);
  try
  {
    std::make_shared<rclcpp::Node>("bad-name");
  }
  catch (const rclcpp::exceptions::InvalidNodeNameError &e)
  {
    CHECK(e.name == "bad-name");
    CHECK(e.name_type == "node name");
    CHECK(e.invalid_index == 3);
    CHECK(std::string(e.what()).find("Invalid node name") == 0);
  }
  CHECK(std::string(rclcpp::exceptions::InvalidParametersException("x").what()) == "x");
  CHECK(std::string(rclcpp::exceptions::ParameterImmutableException("y").what()) == "y");
  CHECK(std::string(rclcpp::exceptions::InvalidQosOverridesException("z").what()) == "z");
  CHECK(std::string(rclcpp::exceptions::UnknownTypeError("t").what()) == "Unknown type: t");
  CHECK(std::string(rclcpp::exceptions::MissingGroupNodeException("timer").what()).find("callback group") !=
        std::string::npos);

  rclcpp::shutdown();
  return conformance::finish();
}
