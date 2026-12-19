// Graph API: node names, names and types by node, endpoint info, service/client counts, graph
// events (workstream N). LWRCL Native sees the entities of this process only, reports default QoS
// and zero GIDs (checks of those are skipped there).
#include "conformance.hpp"

#include <algorithm>
#include <atomic>
#include <thread>

#include "std_msgs/msg/int32.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;
using Int32 = std_msgs::msg::Int32;
using Trigger = std_srvs::srv::Trigger;

template <class Pred>
bool wait_for(Pred pred, std::chrono::milliseconds timeout = 5000ms)
{
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < end)
  {
    if (pred()) return true;
    std::this_thread::sleep_for(20ms);
  }
  return pred();
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  const std::string suffix = conformance::unique_suffix();
  const std::string topic = "/graph_topic_" + suffix;
  const std::string service = "/graph_srv_" + suffix;

  auto a = std::make_shared<rclcpp::Node>("graph_a_" + suffix, "/graph_ns");
  auto b = std::make_shared<rclcpp::Node>("graph_b_" + suffix);
  auto pub = a->create_publisher<Int32>(topic, rclcpp::QoS(7).best_effort());
  auto sub = b->create_subscription<Int32>(topic, rclcpp::QoS(3), [](Int32::ConstSharedPtr) {});
  auto srv = a->create_service<Trigger>(service, [](const std::shared_ptr<Trigger::Request>,
                                                   std::shared_ptr<Trigger::Response>) {});
  auto cli = b->create_client<Trigger>(service);

  conformance::section("node names");
  const std::string a_fqn = "/graph_ns/graph_a_" + suffix;
  const std::string b_fqn = "/graph_b_" + suffix;
  CHECK(wait_for([&] {
    auto names = b->get_node_names();
    return std::count(names.begin(), names.end(), a_fqn) && std::count(names.begin(), names.end(), b_fqn);
  }));
  auto graph = b->get_node_graph_interface();
  CHECK(wait_for([&] {
    auto pairs = graph->get_node_names_and_namespaces();
    return std::count(pairs.begin(), pairs.end(), std::make_pair("graph_a_" + suffix, std::string("/graph_ns"))) > 0;
  }));
  auto enclaves = graph->get_node_names_with_enclaves();
  CHECK(!enclaves.empty());

  conformance::section("names and types");
  CHECK(wait_for([&] {
    auto t = b->get_topic_names_and_types();
    return t.count(topic) && t[topic].size() == 1 && t[topic][0] == "std_msgs/msg/Int32";
  }));
  CHECK(wait_for([&] {
    auto s = b->get_service_names_and_types();
    return s.count(service) && s[service][0] == "std_srvs/srv/Trigger";
  }));
  CHECK(wait_for([&] {
    auto s = b->get_service_names_and_types_by_node("graph_a_" + suffix, "/graph_ns");
    return s.count(service) == 1;
  }));
  CHECK(wait_for([&] {
    auto p = b->get_node_graph_interface()->get_publisher_names_and_types_by_node("graph_a_" + suffix, "/graph_ns");
    return p.count(topic) == 1 && p[topic][0] == "std_msgs/msg/Int32";
  }));
  CHECK(wait_for([&] {
    auto s = a->get_node_graph_interface()->get_subscriber_names_and_types_by_node("graph_b_" + suffix, "/");
    return s.count(topic) == 1;
  }));
  CHECK(wait_for([&] {
    auto c = a->get_node_graph_interface()->get_client_names_and_types_by_node("graph_b_" + suffix, "/");
    return c.count(service) == 1;
  }));
  CHECK_THROWS(b->get_node_graph_interface()->get_publisher_names_and_types_by_node("no_such_node_" + suffix, "/"),
               std::runtime_error);

  conformance::section("counts");
  CHECK(wait_for([&] { return b->count_publishers(topic) == 1 && a->count_subscribers(topic) == 1; }));
  CHECK(wait_for([&] { return b->count_services(service) == 1 && a->count_clients(service) == 1; }));
  CHECK(graph->count_publishers(topic) == 1);

  conformance::section("endpoint info");
  std::vector<rclcpp::TopicEndpointInfo> pubs;
  CHECK(wait_for([&] {
    pubs = b->get_publishers_info_by_topic(topic);
    return pubs.size() == 1;
  }));
  if (pubs.size() == 1)
  {
    CHECK(pubs[0].node_name() == "graph_a_" + suffix);
    CHECK(pubs[0].node_namespace() == "/graph_ns");
    CHECK(pubs[0].topic_type() == "std_msgs/msg/Int32");
    CHECK(pubs[0].endpoint_type() == rclcpp::EndpointType::Publisher);
#if !defined(LWRCL_NATIVE_IPC)
    CHECK(pubs[0].qos_profile().reliability() == rclcpp::ReliabilityPolicy::BestEffort);
#if !defined(CONFORMANCE_REAL_RCLCPP)  // DDS (the reference run uses Fast DDS) does not announce the depth
    CHECK(pubs[0].qos_profile().depth() == 7);
#endif
    const auto &gid = pubs[0].endpoint_gid();
    CHECK(std::any_of(gid.begin(), gid.end(), [](uint8_t v) { return v != 0; }));
#endif
  }
  std::vector<rclcpp::TopicEndpointInfo> subs;
  CHECK(wait_for([&] {
    subs = a->get_subscriptions_info_by_topic(topic);
    return subs.size() == 1;
  }));
  if (subs.size() == 1)
  {
    CHECK(subs[0].node_name() == "graph_b_" + suffix);
    CHECK(subs[0].node_namespace() == "/");
    CHECK(subs[0].endpoint_type() == rclcpp::EndpointType::Subscription);
  }
  CHECK(a->get_publishers_info_by_topic("/no_topic_" + suffix).empty());

#if !defined(LWRCL_NATIVE_IPC)
  conformance::section("endpoint GID == MessageInfo publisher_gid");
  {
    auto gid_pub = a->create_publisher<Int32>(topic + "_gid", 10);
    std::array<uint8_t, 16> seen{};
    std::atomic<bool> got{false};
    auto gid_sub = b->create_subscription<Int32>(topic + "_gid", 10,
                                                 [&](Int32::ConstSharedPtr, const rclcpp::MessageInfo &info) {
                                                   if (got) return;
                                                   const auto &rmw = info.get_rmw_message_info();
                                                   std::copy(rmw.publisher_gid.data, rmw.publisher_gid.data + 16, seen.begin());
                                                   got = true;
                                                 });
    CHECK(conformance::spin_until(b, [&] {
      gid_pub->publish(Int32());
      return got.load();
    }, 5000ms));
    std::vector<rclcpp::TopicEndpointInfo> infos;
    CHECK(wait_for([&] {
      infos = b->get_publishers_info_by_topic(topic + "_gid");
      return infos.size() == 1;
    }));
    if (infos.size() == 1)
      CHECK(std::equal(seen.begin(), seen.end(), infos[0].endpoint_gid().begin()));
  }
#endif

  conformance::section("graph events");
  auto event = b->get_graph_event();
  CHECK(event != nullptr);
  CHECK_THROWS(b->wait_for_graph_change(nullptr, 1ms), rclcpp::exceptions::InvalidEventError);
  CHECK_THROWS(b->wait_for_graph_change(std::make_shared<rclcpp::Event>(), 1ms),
               rclcpp::exceptions::EventNotRegisteredError);
  rclcpp::Publisher<Int32>::SharedPtr late;
  std::thread creator([&] {
    std::this_thread::sleep_for(200ms);
    late = a->create_publisher<Int32>(topic + "_late", 10);
  });
  bool changed = false;
  const auto end = std::chrono::steady_clock::now() + 5s;
  while (!changed && std::chrono::steady_clock::now() < end)
  {
    b->wait_for_graph_change(event, 500ms);
    changed = event->check_and_clear() && b->count_publishers(topic + "_late") == 1;
  }
  creator.join();
  CHECK(changed);
  rclcpp::Event plain;
  CHECK(!plain.check());
  CHECK(!plain.set());
  CHECK(plain.check());
  CHECK(plain.check_and_clear());
  CHECK(!plain.check());

  rclcpp::shutdown();
  return conformance::finish();
}
