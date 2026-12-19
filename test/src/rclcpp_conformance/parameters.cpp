// rclcpp parameter infrastructure: undeclared parameters, overrides, list/describe, the parameter
// services through Sync/AsyncParametersClient from another node, and /parameter_events through
// ParameterEventHandler, ParameterValue and the ParameterValue / ParameterType declare_parameter
// overloads. One source for real rclcpp (Jazzy) and LWRCL (Zenoh, Native).
// conformance-libs-rclcpp: -lrcl_interfaces__rosidl_generator_c
#include "conformance.hpp"

#include <atomic>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rcl_interfaces/msg/parameter_event.hpp"
#include "rclcpp/parameter_client.hpp"
#include "rclcpp/parameter_event_handler.hpp"
#include "rclcpp/parameter_events_filter.hpp"
#include "rclcpp/parameter_value.hpp"
#include "rcl_interfaces/msg/parameter_value.hpp"

using conformance::section;
using namespace std::chrono_literals;

static bool contains(const std::vector<std::string> &v, const std::string &s)
{
  for (const auto &e : v)
    if (e == s) return true;
  return false;
}

static void test_undeclared()
{
  section("allow_undeclared_parameters");
  auto strict = std::make_shared<rclcpp::Node>("param_strict_" + conformance::unique_suffix());
  CHECK_THROWS(strict->set_parameter(rclcpp::Parameter("nope", 1)), rclcpp::exceptions::ParameterNotDeclaredException);
  CHECK_THROWS(strict->set_parameters({rclcpp::Parameter("nope", 1)}), rclcpp::exceptions::ParameterNotDeclaredException);
  CHECK_THROWS(strict->set_parameters_atomically({rclcpp::Parameter("nope", 1)}),
               rclcpp::exceptions::ParameterNotDeclaredException);
  CHECK(!strict->has_parameter("nope"));
  CHECK_THROWS(strict->get_parameter("nope"), rclcpp::exceptions::ParameterNotDeclaredException);
  CHECK_THROWS(strict->describe_parameter("nope"), rclcpp::exceptions::ParameterNotDeclaredException);
  CHECK_THROWS(strict->get_parameter_types({"nope"}), rclcpp::exceptions::ParameterNotDeclaredException);

  auto loose = std::make_shared<rclcpp::Node>("param_loose_" + conformance::unique_suffix(),
                                              rclcpp::NodeOptions().allow_undeclared_parameters(true));
  CHECK(loose->get_node_options().allow_undeclared_parameters());
  CHECK(loose->set_parameter(rclcpp::Parameter("free", 3)).successful);
  CHECK(loose->has_parameter("free"));
  CHECK(loose->get_parameter("free").as_int() == 3);
  CHECK(loose->set_parameter(rclcpp::Parameter("free", "text")).successful); // implicitly declared: dynamic
  CHECK(loose->get_parameter("free").as_string() == "text");
  CHECK(loose->get_parameter("unknown").get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET);
  CHECK(loose->get_parameter_types({"unknown"}).at(0) == rclcpp::ParameterType::PARAMETER_NOT_SET);
  CHECK(loose->describe_parameter("unknown").name == "unknown");
  // Setting a dynamically typed parameter to "not set" undeclares it.
  CHECK(loose->set_parameter(rclcpp::Parameter("free")).successful);
  CHECK(!loose->has_parameter("free"));
}

static void test_overrides()
{
  section("overrides");
  auto node = std::make_shared<rclcpp::Node>(
      "param_overrides_" + conformance::unique_suffix(),
      rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("ov", 42), rclcpp::Parameter("ovs", "o")}));
  CHECK(node->declare_parameter("ov", 1) == 42);
  CHECK(node->declare_parameter("ovs", std::string("d")) == "o");
  CHECK(!node->has_parameter("unused"));

  auto automatic = std::make_shared<rclcpp::Node>(
      "param_auto_" + conformance::unique_suffix(),
      rclcpp::NodeOptions()
          .parameter_overrides({rclcpp::Parameter("a.b", 1), rclcpp::Parameter("s", "x")})
          .automatically_declare_parameters_from_overrides(true));
  CHECK(automatic->has_parameter("a.b") && automatic->get_parameter("a.b").as_int() == 1);
  CHECK(automatic->has_parameter("s") && automatic->get_parameter("s").as_string() == "x");
  CHECK_THROWS(automatic->declare_parameter("s", std::string("again")),
               rclcpp::exceptions::ParameterAlreadyDeclaredException);

  auto args = std::make_shared<rclcpp::Node>(
      "param_args_" + conformance::unique_suffix(),
      rclcpp::NodeOptions().arguments({"--ros-args", "-p", "argp:=7", "-p", "argd:=2.5"}).use_global_arguments(false));
  CHECK(args->get_node_options().arguments().size() == 5);
  CHECK(!args->get_node_options().use_global_arguments());
  CHECK(args->declare_parameter("argp", 0) == 7);
  CHECK(args->declare_parameter("argd", 0.0) == 2.5);
}

static void test_list_describe()
{
  section("list and describe");
  auto node = std::make_shared<rclcpp::Node>("param_list_" + conformance::unique_suffix());
  node->declare_parameter("p1", 1);
  node->declare_parameter("g.a", 2);
  node->declare_parameter("g.b", 3);
  node->declare_parameter("g.sub.c", 4);
  auto all = node->list_parameters({}, 0);
  CHECK(contains(all.names, "p1") && contains(all.names, "g.a") && contains(all.names, "g.sub.c"));
  CHECK(contains(all.prefixes, "g") && contains(all.prefixes, "g.sub"));
  auto top = node->list_parameters({}, 1);
  CHECK(contains(top.names, "p1") && !contains(top.names, "g.a"));
  auto g1 = node->list_parameters({"g"}, 1);
  CHECK(g1.names.size() == 2 && contains(g1.names, "g.a") && contains(g1.names, "g.b"));
  CHECK(g1.prefixes.size() == 1 && g1.prefixes[0] == "g");
  auto g0 = node->list_parameters({"g"}, 0);
  CHECK(g0.names.size() == 3 && contains(g0.names, "g.sub.c"));
  CHECK(node->list_parameters({"g.sub"}, 0).names.size() == 1);
  CHECK(node->list_parameters({"g.su"}, 0).names.empty());

  rcl_interfaces::msg::ParameterDescriptor d;
  d.description = "a ranged value";
  d.additional_constraints = "even";
  rcl_interfaces::msg::IntegerRange range;
  range.from_value = 0;
  range.to_value = 10;
  range.step = 2;
  d.integer_range.push_back(range);
  node->declare_parameter("ranged", 4, d);
  auto described = node->describe_parameter("ranged");
  CHECK(described.name == "ranged");
  CHECK(described.type == rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER);
  CHECK(described.description == "a ranged value" && described.additional_constraints == "even");
  CHECK(described.integer_range.size() == 1 && described.integer_range[0].step == 2);
  CHECK(!described.read_only && !described.dynamic_typing);
  CHECK(node->set_parameter(rclcpp::Parameter("ranged", 6)).successful);
  CHECK(!node->set_parameter(rclcpp::Parameter("ranged", 5)).successful); // off the step
  CHECK(node->set_parameter(rclcpp::Parameter("ranged", 10)).successful);
  CHECK(node->get_parameter_types({"p1", "ranged"}) ==
        (std::vector<uint8_t>{rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER,
                              rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER}));
  CHECK(node->describe_parameters({"p1", "g.a"}).size() == 2);
  // Statically typed parameters cannot be set to "not set".
  CHECK(!node->set_parameter(rclcpp::Parameter("p1")).successful);
  CHECK(node->has_parameter("p1"));
}

static void test_remote()
{
  section("parameter services and events");
  const std::string suffix = conformance::unique_suffix();
  const std::string server_name = "param_server_" + suffix;
  auto server = std::make_shared<rclcpp::Node>(server_name);
  server->declare_parameter("speed", 10);
  server->declare_parameter("label", std::string("slow"));
  rcl_interfaces::msg::ParameterDescriptor ro;
  ro.read_only = true;
  ro.description = "fixed";
  server->declare_parameter("fixed", 1.5, ro);
  server->declare_parameter("nested.value", true);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(server);
  std::thread spinner([&executor]() { executor.spin(); });

  auto client_node = std::make_shared<rclcpp::Node>("param_client_" + suffix);
  auto handler = std::make_shared<rclcpp::ParameterEventHandler>(client_node);
  std::atomic<int> speed_seen{-1};
  auto parameter_handle = handler->add_parameter_callback(
      "speed", [&speed_seen](const rclcpp::Parameter &p) { speed_seen = static_cast<int>(p.as_int()); }, "/" + server_name);
  std::atomic<bool> event_seen{false};
  std::atomic<bool> event_has_stamp{false};
  auto event_handle = handler->add_parameter_event_callback(
      [&event_seen, &event_has_stamp, server_name](const rcl_interfaces::msg::ParameterEvent &event) {
        if (event.node != "/" + server_name) return;
        rclcpp::Parameter p;
        if (rclcpp::ParameterEventHandler::get_parameter_from_event(event, p, "label", "/" + server_name) &&
            p.as_string() == "fast")
        {
          event_has_stamp = event.stamp.sec > 0;
          event_seen = true;
        }
      });

  auto client = std::make_shared<rclcpp::SyncParametersClient>(client_node, server_name);
  CHECK(client->wait_for_service(10s));
  CHECK(client->service_is_ready());

  auto listed = client->list_parameters({}, 0);
  CHECK(contains(listed.names, "speed") && contains(listed.names, "nested.value") && contains(listed.prefixes, "nested"));
  CHECK(client->list_parameters({"nested"}, 1).names.size() == 1);
  CHECK(client->has_parameter("speed") && !client->has_parameter("nope"));

  auto values = client->get_parameters({"speed", "label"});
  CHECK(values.size() == 2 && values[0].as_int() == 10 && values[1].as_string() == "slow");
  CHECK(values.size() == 2 && values[0].get_name() == "speed");
  CHECK(client->get_parameters({"speed", "nope"}).empty()); // undeclared: empty response, as rclcpp
  CHECK(client->get_parameter<int>("speed", 0) == 10);
  CHECK(client->get_parameter<int>("nope", 5) == 5);

  auto types = client->get_parameter_types({"speed", "fixed"});
  CHECK(types.size() == 2 && types[0] == rclcpp::ParameterType::PARAMETER_INTEGER &&
        types[1] == rclcpp::ParameterType::PARAMETER_DOUBLE);
  auto descriptors = client->describe_parameters({"fixed"});
  CHECK(descriptors.size() == 1 && descriptors[0].read_only && descriptors[0].description == "fixed");
  CHECK(client->describe_parameters({"nope"}).empty());

  auto results = client->set_parameters({rclcpp::Parameter("speed", 20), rclcpp::Parameter("nope", 1),
                                         rclcpp::Parameter("speed", "wrong"), rclcpp::Parameter("fixed", 2.5)});
  CHECK(results.size() == 4);
  CHECK(results.size() == 4 && results[0].successful);
  CHECK(results.size() == 4 && !results[1].successful && !results[1].reason.empty()); // not declared
  CHECK(results.size() == 4 && !results[2].successful); // wrong type
  CHECK(results.size() == 4 && !results[3].successful); // read-only
  CHECK(server->get_parameter("speed").as_int() == 20);
  CHECK(conformance::spin_until(client_node, [&]() { return speed_seen.load() == 20; }));

  auto atomic = client->set_parameters_atomically({rclcpp::Parameter("speed", 30), rclcpp::Parameter("label", "fast")});
  CHECK(atomic.successful);
  CHECK(server->get_parameter("label").as_string() == "fast");
  CHECK(conformance::spin_until(client_node, [&]() { return event_seen.load() && speed_seen.load() == 30; }));
  CHECK(event_has_stamp.load());
  CHECK(!client->set_parameters_atomically({rclcpp::Parameter("speed", 40), rclcpp::Parameter("nope", 1)}).successful);
  CHECK(server->get_parameter("speed").as_int() == 30);
  auto deleted = client->delete_parameters({"speed"});
  CHECK(deleted.size() == 1 && !deleted[0].successful); // statically typed

  // Asynchronous client with a callback.
  auto async_client = std::make_shared<rclcpp::AsyncParametersClient>(client_node, server_name);
  CHECK(async_client->wait_for_service(5s));
  std::atomic<bool> callback_ran{false};
  auto future = async_client->get_parameters(
      {"label"}, [&callback_ran](std::shared_future<std::vector<rclcpp::Parameter>>) { callback_ran = true; });
  CHECK(conformance::spin_until(client_node, [&]() { return future.wait_for(0s) == std::future_status::ready; }));
  CHECK(future.get().size() == 1 && future.get()[0].as_string() == "fast");
  CHECK(conformance::spin_until(client_node, [&]() { return callback_ran.load(); }));
  auto list_future = async_client->list_parameters({"nested"}, 0);
  CHECK(conformance::spin_until(client_node, [&]() { return list_future.wait_for(0s) == std::future_status::ready; }));
  CHECK(list_future.get().names.size() == 1);

  // ParameterEventsFilter over a received event.
  std::atomic<bool> filtered{false};
  auto filter_handle = handler->add_parameter_event_callback(
      [&filtered, server_name](const rcl_interfaces::msg::ParameterEvent &event) {
        if (event.node != "/" + server_name) return;
        auto shared = std::make_shared<rcl_interfaces::msg::ParameterEvent>(event);
        rclcpp::ParameterEventsFilter filter(shared, {"label"}, {rclcpp::ParameterEventsFilter::EventType::CHANGED});
        if (filter.get_events().size() == 1 && filter.get_events()[0].second->value.string_value == "faster") filtered = true;
      });
  server->set_parameter(rclcpp::Parameter("label", "faster"));
  CHECK(conformance::spin_until(client_node, [&]() { return filtered.load(); }));
  handler->remove_parameter_event_callback(filter_handle);
  handler->remove_parameter_callback(parameter_handle);
  handler->remove_parameter_event_callback(event_handle);

  // A node without parameter services.
  auto quiet = std::make_shared<rclcpp::Node>("param_quiet_" + suffix, rclcpp::NodeOptions().start_parameter_services(false));
  auto quiet_client = std::make_shared<rclcpp::SyncParametersClient>(client_node, "param_quiet_" + suffix);
  CHECK(!quiet_client->wait_for_service(500ms));

  executor.cancel();
  spinner.join();
}

// The node's parameter overrides: on rclcpp through NodeParametersInterface; on LWRCL from the node.
template <class NodePtr>
static std::map<std::string, rclcpp::ParameterValue> overrides_of(const NodePtr &node)
{
#ifdef CONFORMANCE_REAL_RCLCPP
  return node->get_node_parameters_interface()->get_parameter_overrides();
#else
  return node->get_parameter_overrides();
#endif
}

static void test_parameter_value()
{
  section("ParameterValue");
  rclcpp::ParameterValue unset;
  CHECK(unset.get_type() == rclcpp::PARAMETER_NOT_SET);
  CHECK(rclcpp::to_string(unset) == "not set");
  CHECK(rclcpp::ParameterValue(true).get<bool>());
  CHECK(rclcpp::ParameterValue(7).get_type() == rclcpp::PARAMETER_INTEGER);
  CHECK(rclcpp::ParameterValue(int64_t(1) << 40).get<rclcpp::PARAMETER_INTEGER>() == (int64_t(1) << 40));
  CHECK(rclcpp::ParameterValue(7).get<int>() == 7);
  CHECK(rclcpp::ParameterValue(1.5f).get_type() == rclcpp::PARAMETER_DOUBLE);
  CHECK(rclcpp::ParameterValue(2.5).get<double>() == 2.5);
  CHECK(rclcpp::ParameterValue("text").get<std::string>() == "text");
  CHECK(rclcpp::ParameterValue(std::string("s")).get<rclcpp::PARAMETER_STRING>() == "s");
  CHECK(rclcpp::ParameterValue(std::vector<uint8_t>{1, 2}).get_type() == rclcpp::PARAMETER_BYTE_ARRAY);
  CHECK(rclcpp::ParameterValue(std::vector<bool>{true, false}).get<std::vector<bool>>().size() == 2);
  CHECK((rclcpp::ParameterValue(std::vector<int>{1, 2}).get<std::vector<int64_t>>() == std::vector<int64_t>{1, 2}));
  CHECK(rclcpp::ParameterValue(std::vector<int64_t>{3}).get_type() == rclcpp::PARAMETER_INTEGER_ARRAY);
  CHECK((rclcpp::ParameterValue(std::vector<float>{0.5f}).get<std::vector<double>>() == std::vector<double>{0.5}));
  CHECK(rclcpp::ParameterValue(std::vector<double>{1.0}).get_type() == rclcpp::PARAMETER_DOUBLE_ARRAY);
  CHECK((rclcpp::ParameterValue(std::vector<std::string>{"a"}).get<rclcpp::PARAMETER_STRING_ARRAY>() ==
         std::vector<std::string>{"a"}));
  CHECK_THROWS(rclcpp::ParameterValue("x").get<int>(), rclcpp::ParameterTypeException);
  CHECK_THROWS(unset.get<rclcpp::PARAMETER_BOOL>(), rclcpp::ParameterTypeException);
  CHECK(rclcpp::ParameterValue(3) == rclcpp::ParameterValue(int64_t(3)));
  CHECK(rclcpp::ParameterValue(3) != rclcpp::ParameterValue(3.0));
  CHECK(rclcpp::to_string(rclcpp::ParameterValue(true)) == "true");
  CHECK(rclcpp::to_string(rclcpp::ParameterValue(std::vector<int>{1, 2})) == "[1, 2]");
  CHECK(rclcpp::to_string(rclcpp::ParameterValue("x")) == "x");
  // To and from rcl_interfaces::msg::ParameterValue.
  const auto msg = rclcpp::ParameterValue(std::vector<std::string>{"p", "q"}).to_value_msg();
  CHECK(msg.type == rcl_interfaces::msg::ParameterType::PARAMETER_STRING_ARRAY && msg.string_array_value.size() == 2);
  CHECK(rclcpp::ParameterValue(msg) == rclcpp::ParameterValue(std::vector<std::string>{"p", "q"}));
  CHECK(rclcpp::ParameterValue(rclcpp::ParameterValue(9).to_value_msg()).get<int64_t>() == 9);
  // Parameter <-> ParameterValue.
  rclcpp::Parameter named("pv", rclcpp::ParameterValue(4.0));
  CHECK(named.get_name() == "pv" && named.get_type() == rclcpp::PARAMETER_DOUBLE && named.as_double() == 4.0);
  CHECK(named.get_parameter_value() == rclcpp::ParameterValue(4.0));
  CHECK(rclcpp::Parameter("n").get_parameter_value().get_type() == rclcpp::PARAMETER_NOT_SET);

  section("declare_parameter(ParameterValue / ParameterType)");
  auto node = std::make_shared<rclcpp::Node>(
      "param_value_" + conformance::unique_suffix(),
      rclcpp::NodeOptions().parameter_overrides(
          {rclcpp::Parameter("ov_int", 5), rclcpp::Parameter("ov_str", "s"), rclcpp::Parameter("ov_value", 8)}));
  CHECK(node->declare_parameter("vi", rclcpp::ParameterValue(4)).get<int64_t>() == 4);
  CHECK(node->describe_parameter("vi").type == rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER);
  CHECK(!node->set_parameter(rclcpp::Parameter("vi", "x")).successful); // statically typed
  CHECK(node->declare_parameter("ov_value", rclcpp::ParameterValue(1)).get<int>() == 8);
  CHECK(node->declare_parameter("ignored", rclcpp::ParameterValue(1), rcl_interfaces::msg::ParameterDescriptor(), true)
            .get<int>() == 1);
  CHECK_THROWS(node->declare_parameter("vn", rclcpp::ParameterValue()), rclcpp::exceptions::InvalidParameterTypeException);
  CHECK(!node->has_parameter("vn"));
  rcl_interfaces::msg::ParameterDescriptor dynamic;
  dynamic.dynamic_typing = true;
  CHECK(node->declare_parameter("vd", rclcpp::ParameterValue(), dynamic).get_type() == rclcpp::PARAMETER_NOT_SET);
  CHECK(node->set_parameter(rclcpp::Parameter("vd", "any")).successful);
  CHECK(node->declare_parameter("ov_int", rclcpp::PARAMETER_INTEGER).get<int64_t>() == 5);
  CHECK_THROWS(node->declare_parameter("ov_str", rclcpp::PARAMETER_INTEGER),
               rclcpp::exceptions::InvalidParameterTypeException);
  CHECK_THROWS(node->declare_parameter("tn", rclcpp::PARAMETER_NOT_SET), std::invalid_argument);
  // Without an override: declared, unset, statically typed.
  CHECK(node->declare_parameter("t0", rclcpp::PARAMETER_INTEGER).get_type() == rclcpp::PARAMETER_NOT_SET);
  CHECK(node->has_parameter("t0"));
  CHECK(node->describe_parameter("t0").type == rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER);
  CHECK(!node->set_parameter(rclcpp::Parameter("t0", "x")).successful);
  CHECK(node->set_parameter(rclcpp::Parameter("t0", 3)).successful);
  CHECK(node->get_parameter("t0").as_int() == 3);
  CHECK_THROWS(node->declare_parameter("vi", rclcpp::ParameterValue(1)),
               rclcpp::exceptions::ParameterAlreadyDeclaredException);

  section("get_parameter_overrides");
  const auto overrides = overrides_of(node);
  CHECK(overrides.size() == 3);
  CHECK(overrides.count("ov_int") && overrides.at("ov_int").get<int64_t>() == 5);
  CHECK(overrides.count("ov_str") && overrides.at("ov_str").get<std::string>() == "s");
  auto args = std::make_shared<rclcpp::Node>(
      "param_value_args_" + conformance::unique_suffix(),
      rclcpp::NodeOptions().arguments({"--ros-args", "-p", "from_args:=1.5"}).use_global_arguments(false));
  const auto from_args = overrides_of(args);
  CHECK(from_args.size() == 1 && from_args.count("from_args") && from_args.at("from_args").get<double>() == 1.5);
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  test_undeclared();
  test_overrides();
  test_list_describe();
  test_parameter_value();
  test_remote();
  rclcpp::shutdown();
  return conformance::finish();
}
