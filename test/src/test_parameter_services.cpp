// rclcpp parameter infrastructure on LWRCL: the generated rcl_interfaces classes carry
// Jazzy's type hashes, the parameter services answer Sync/AsyncParametersClient, changes reach
// ParameterEventHandler, and undeclared parameters follow rclcpp (allow_undeclared_parameters).
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/parameter_event.hpp"
#include "rcl_interfaces/srv/describe_parameters.hpp"
#include "rcl_interfaces/srv/get_parameter_types.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "rcl_interfaces/srv/list_parameters.hpp"
#include "rcl_interfaces/srv/set_parameters.hpp"
#include "rcl_interfaces/srv/set_parameters_atomically.hpp"
#include "core/parameter_msg.hpp"

using namespace std::chrono_literals;

class ParameterServicesTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
};

#ifndef LWRCL_MIDDLEWARE_NODE
TEST_F(ParameterServicesTest, GeneratedTypesHaveJazzyTypeHashes)
{
  // The parameter services and /parameter_events use the generated rcl_interfaces classes; the hashes
  // computed from them must be ROS 2 Jazzy's (rcl_interfaces/**/*.json) for rmw_zenoh_cpp peers to match.
  using namespace rcl_interfaces::srv;
  using lwrcl::zenoh_compat::get_service_type_hash;
  EXPECT_EQ(lwrcl::zenoh_compat::get_type_hash<rcl_interfaces::msg::ParameterEvent>(),
            "RIHS01_043e627780fcad87a22d225bc2a037361dba713fca6a6b9f4b869a5aa0393204");
  EXPECT_EQ((get_service_type_hash<ListParameters_Request, ListParameters_Response>()),
            "RIHS01_3e6062bfbb27bfb8730d4cef2558221f51a11646d78e7bb30a1e83afac3aad9d");
  EXPECT_EQ((get_service_type_hash<DescribeParameters_Request, DescribeParameters_Response>()),
            "RIHS01_845b484d71eb0673dae682f2e3ba3c4851a65a3dcfb97bddd82c5b57e91e4cff");
  EXPECT_EQ((get_service_type_hash<GetParameters_Request, GetParameters_Response>()),
            "RIHS01_bf9803d5c74cf989a5de3e0c2e99444599a627c7ff75f97b8c05b01003675cbc");
  EXPECT_EQ((get_service_type_hash<GetParameterTypes_Request, GetParameterTypes_Response>()),
            "RIHS01_da199c878688b3e530bdfe3ca8f74cb9fa0c303101e980a9e8f260e25e1c80ca");
  EXPECT_EQ((get_service_type_hash<SetParameters_Request, SetParameters_Response>()),
            "RIHS01_56eed9a67e169f9cb6c1f987bc88f868c14a8fc9f743a263bc734c154015d7e0");
  EXPECT_EQ((get_service_type_hash<SetParametersAtomically_Request, SetParametersAtomically_Response>()),
            "RIHS01_0e192ef259c07fc3c07a13191d27002222e65e00ccec653ca05e856f79285fcd");
}

#endif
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
  auto server = rclcpp::Node::make_shared("ps_server", "/ps",
      rclcpp::NodeOptions().start_parameter_services(true).start_parameter_event_publisher(true));
  server->declare_parameter("speed", 1);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(server);
  // An ASSERT_* failure must also stop and join the executor.
  struct ScopedSpin
  {
    rclcpp::executors::SingleThreadedExecutor &executor;
    std::thread thread{[this] { executor.spin(); }};
    ~ScopedSpin()
    {
      executor.cancel();
      thread.join();
    }
  } spinner{executor};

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
}

TEST_F(ParameterServicesTest, NoServicesWhenDisabled)
{
  auto quiet = rclcpp::Node::make_shared("ps_quiet", "", rclcpp::NodeOptions().start_parameter_services(false));
  auto client_node = rclcpp::Node::make_shared("ps_quiet_client");
  rclcpp::SyncParametersClient client(client_node, "/ps_quiet");
  EXPECT_FALSE(client.wait_for_service(300ms));
}
