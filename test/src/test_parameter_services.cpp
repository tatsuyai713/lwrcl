// rclcpp parameter infrastructure on LWRCL (Zenoh): the wire types serialize as the generated
// rcl_interfaces classes, the parameter services answer Sync/AsyncParametersClient, changes reach
// ParameterEventHandler, and undeclared parameters follow rclcpp (allow_undeclared_parameters).
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/parameter_event.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "core/parameter_msg.hpp"

using namespace std::chrono_literals;

class ParameterServicesTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(ParameterServicesTest, WireTypesMatchGeneratedTypes)
{
  lwrcl::parameter_wire::ParameterEvent wire;
  wire.node = "/n";
  wire.stamp.sec = 3;
  wire.changed_parameters.push_back(lwrcl::parameter_msg::parameter_to_msg<lwrcl::parameter_wire::Parameter>(
      rclcpp::Parameter("v", std::vector<std::string>{"a", "b"})));
  auto bytes = lwrcl::Serialization<lwrcl::parameter_wire::ParameterEvent>::serialize_to_vector(wire);
  rcl_interfaces::msg::ParameterEvent generated;
  lwrcl::Serialization<rcl_interfaces::msg::ParameterEvent>::deserialize_from_buffer(bytes.data(), bytes.size(), &generated);
  ASSERT_EQ(generated.changed_parameters.size(), 1u);
  EXPECT_EQ(generated.changed_parameters[0].value.string_array_value[1], "b");
  EXPECT_EQ(lwrcl::Serialization<rcl_interfaces::msg::ParameterEvent>::serialize_to_vector(generated), bytes);
  lwrcl::parameter_wire::register_type_hashes();
  // The hash LWRCL registers for the wire type is the one computed from the generated type.
  EXPECT_EQ(lwrcl::zenoh_compat::get_type_hash<lwrcl::parameter_wire::ParameterEvent>(),
            lwrcl::zenoh_compat::get_type_hash<rcl_interfaces::msg::ParameterEvent>());
  EXPECT_EQ((lwrcl::zenoh_compat::get_service_type_hash<lwrcl::parameter_wire::GetParameters_Request,
                                                        lwrcl::parameter_wire::GetParameters_Response>()),
            (lwrcl::zenoh_compat::get_service_type_hash<rcl_interfaces::srv::GetParameters_Request,
                                                        rcl_interfaces::srv::GetParameters_Response>()));
}

TEST_F(ParameterServicesTest, UndeclaredParametersFollowRclcpp)
{
  auto strict = rclcpp::Node::make_shared("ps_strict");
  EXPECT_THROW(strict->set_parameter(rclcpp::Parameter("x", 1)), rclcpp::exceptions::ParameterNotDeclaredException);
  EXPECT_FALSE(strict->has_parameter("x"));
  auto loose = rclcpp::Node::make_shared("ps_loose", rclcpp::NodeOptions().allow_undeclared_parameters(true));
  EXPECT_TRUE(loose->set_parameter(rclcpp::Parameter("x", 1)).successful);
  EXPECT_EQ(loose->get_parameter("x").as_int(), 1);
  EXPECT_EQ(loose->get_parameter("y").get_type(), rclcpp::ParameterType::PARAMETER_NOT_SET);
}

TEST_F(ParameterServicesTest, ListDepthAndPrefixes)
{
  auto node = rclcpp::Node::make_shared("ps_list");
  node->declare_parameter("a.b.c", 1);
  node->declare_parameter("a.d", 2);
  auto r = node->list_parameters({"a"}, 1);
  ASSERT_EQ(r.names.size(), 1u);
  EXPECT_EQ(r.names[0], "a.d");
  EXPECT_EQ(node->list_parameters({"a"}, 0).names.size(), 2u);
  EXPECT_EQ(node->list_parameters({}, 0).prefixes, (std::vector<std::string>{"a.b", "a"}));
}

TEST_F(ParameterServicesTest, ServicesAndEvents)
{
  auto server = rclcpp::Node::make_shared("ps_server", "/ps");
  server->declare_parameter("speed", 1);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(server);
  std::thread spinner([&executor]() { executor.spin(); });

  auto client_node = rclcpp::Node::make_shared("ps_client", "/ps");
  rclcpp::ParameterEventHandler handler(client_node);
  std::atomic<int64_t> seen{0};
  auto handle = handler.add_parameter_callback("speed", [&seen](const rclcpp::Parameter &p) { seen = p.as_int(); },
                                               "ps_server");
  rclcpp::SyncParametersClient client(client_node, "ps_server");
  ASSERT_TRUE(client.wait_for_service(10s));
  EXPECT_EQ(client.get_parameter<int>("speed", 0), 1);
  auto results = client.set_parameters({rclcpp::Parameter("speed", 5), rclcpp::Parameter("nope", 1)});
  ASSERT_EQ(results.size(), 2u);
  EXPECT_TRUE(results[0].successful);
  EXPECT_FALSE(results[1].successful);
  EXPECT_EQ(server->get_parameter("speed").as_int(), 5);
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (seen.load() != 5 && std::chrono::steady_clock::now() < deadline)
  {
    rclcpp::spin_some(client_node);
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_EQ(seen.load(), 5);
  executor.cancel();
  spinner.join();
}

TEST_F(ParameterServicesTest, NoServicesWhenDisabled)
{
  auto quiet = rclcpp::Node::make_shared("ps_quiet", "", rclcpp::NodeOptions().start_parameter_services(false));
  auto client_node = rclcpp::Node::make_shared("ps_quiet_client");
  rclcpp::SyncParametersClient client(client_node, "/ps_quiet");
  EXPECT_FALSE(client.wait_for_service(300ms));
}
