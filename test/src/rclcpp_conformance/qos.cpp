// rclcpp::QoS builder set and profiles, rmw QoS names, qos_check_compatible, SerializedMessage,
// Serialization and MessageInfo (workstream N).
#include "conformance.hpp"

#include <atomic>
#include <cstring>

#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#include "std_msgs/msg/color_rgba.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  const std::string suffix = conformance::unique_suffix();

  conformance::section("QoS builders and getters");
  rclcpp::QoS q(5);
  CHECK(q.depth() == 5);
  CHECK(q.history() == rclcpp::HistoryPolicy::KeepLast);
  CHECK(q.reliability() == rclcpp::ReliabilityPolicy::Reliable);
  CHECK(q.durability() == rclcpp::DurabilityPolicy::Volatile);
  q.best_effort().transient_local().keep_all();
  CHECK(q.reliability() == rclcpp::ReliabilityPolicy::BestEffort);
  CHECK(q.durability() == rclcpp::DurabilityPolicy::TransientLocal);
  CHECK(q.history() == rclcpp::HistoryPolicy::KeepAll);
  q.reliable().durability_volatile().keep_last(7);
  CHECK(q.depth() == 7);
  CHECK(q.reliability() == rclcpp::ReliabilityPolicy::Reliable);
  q.history(rclcpp::HistoryPolicy::KeepLast).reliability(rclcpp::ReliabilityPolicy::BestEffort)
      .durability(rclcpp::DurabilityPolicy::TransientLocal).liveliness(rclcpp::LivelinessPolicy::ManualByTopic);
  CHECK(q.liveliness() == rclcpp::LivelinessPolicy::ManualByTopic);
  q.deadline(rclcpp::Duration(1, 0)).lifespan(std::chrono::milliseconds(500)).liveliness_lease_duration(2s);
  CHECK(q.deadline() == rclcpp::Duration(1, 0));
  CHECK(q.lifespan() == rclcpp::Duration(0, 500000000));
  CHECK(q.liveliness_lease_duration() == rclcpp::Duration(2, 0));
  rclcpp::Duration as_duration = q.deadline();
  CHECK(as_duration.nanoseconds() == 1000000000LL);
  q.avoid_ros_namespace_conventions(true);
  CHECK(q.avoid_ros_namespace_conventions());
  CHECK(q.get_rmw_qos_profile().depth == 7);
  CHECK(q.get_rmw_qos_profile().reliability == RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
  CHECK(q.get_rmw_qos_profile().durability == RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
  CHECK(q.get_rmw_qos_profile().deadline.sec == 1);
  rclcpp::QoS same = q;
  CHECK(same == q);
  same.keep_last(8);
  CHECK(same != q);
  rclcpp::QoS implicit_depth = 10;
  CHECK(implicit_depth.depth() == 10);
  CHECK(rclcpp::QoS(rclcpp::KeepAll()).history() == rclcpp::HistoryPolicy::KeepAll);
  CHECK(rclcpp::QoS(rclcpp::KeepLast(3)).depth() == 3);
  q.history(RMW_QOS_POLICY_HISTORY_KEEP_ALL).reliability(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  CHECK(q.history() == rclcpp::HistoryPolicy::KeepAll);
  CHECK(q.reliability() == rclcpp::ReliabilityPolicy::Reliable);
  q.reliability(rclcpp::ReliabilityPolicy::BestAvailable).durability(rclcpp::DurabilityPolicy::BestAvailable);
  CHECK(q.reliability() == rclcpp::ReliabilityPolicy::BestAvailable);

  conformance::section("profiles and rmw names");
  CHECK(rclcpp::SensorDataQoS().reliability() == rclcpp::ReliabilityPolicy::BestEffort);
  CHECK(rclcpp::SensorDataQoS().depth() == 5);
  CHECK(rclcpp::ParametersQoS().depth() == 1000);
  CHECK(rclcpp::ServicesQoS().reliability() == rclcpp::ReliabilityPolicy::Reliable);
  CHECK(rclcpp::ParameterEventsQoS().depth() == 1000);
  CHECK(rclcpp::RosoutQoS().durability() == rclcpp::DurabilityPolicy::TransientLocal);
  CHECK(rclcpp::RosoutQoS().depth() == 1000);
  CHECK(rclcpp::RosoutQoS().lifespan() == rclcpp::Duration(10, 0));
  CHECK(rclcpp::ClockQoS().depth() == 1);
  CHECK(rclcpp::ClockQoS().reliability() == rclcpp::ReliabilityPolicy::BestEffort);
  CHECK(rclcpp::BestAvailableQoS().reliability() == rclcpp::ReliabilityPolicy::BestAvailable);
  CHECK(rclcpp::BestAvailableQoS().durability() == rclcpp::DurabilityPolicy::BestAvailable);
  CHECK(rclcpp::BestAvailableQoS().depth() == 10);
  CHECK(rclcpp::SensorDataQoS(rclcpp::KeepLast(2)).depth() == 2);
  rmw_qos_profile_t profile = rmw_qos_profile_sensor_data;
  CHECK(profile.depth == 5);
  CHECK(profile.reliability == RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
  profile.depth = 3;
  rclcpp::QoS from_profile(rclcpp::QoSInitialization(profile.history, profile.depth), profile);
  CHECK(from_profile.depth() == 3);
  CHECK(from_profile.reliability() == rclcpp::ReliabilityPolicy::BestEffort);
  CHECK(rmw_qos_profile_default.depth == 10);
  CHECK(rmw_qos_profile_parameters.depth == 1000);
  CHECK(rmw_qos_profile_services_default.reliability == RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  CHECK(rmw_qos_profile_parameter_events.depth == 1000);
  CHECK(rmw_qos_profile_system_default.reliability == RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT);
  CHECK(rmw_qos_profile_best_available.reliability == RMW_QOS_POLICY_RELIABILITY_BEST_AVAILABLE);
  rmw_time_t rt;
  rt.sec = 1;
  rt.nsec = 2;
  CHECK(rclcpp::Duration::from_rmw_time(rt).nanoseconds() == 1000000002LL);

  conformance::section("qos_check_compatible");
  auto ok = rclcpp::qos_check_compatible(rclcpp::QoS(10).reliable(), rclcpp::QoS(10).best_effort());
  CHECK(ok.compatibility != rclcpp::QoSCompatibility::Error);  // rclcpp: Warning (system-default liveliness)
  auto bad = rclcpp::qos_check_compatible(rclcpp::QoS(10).best_effort(), rclcpp::QoS(10).reliable());
  CHECK(bad.compatibility == rclcpp::QoSCompatibility::Error);
  CHECK(!bad.reason.empty());
  auto dur = rclcpp::qos_check_compatible(rclcpp::QoS(10).durability_volatile(), rclcpp::QoS(10).transient_local());
  CHECK(dur.compatibility == rclcpp::QoSCompatibility::Error);
  auto deadline = rclcpp::qos_check_compatible(rclcpp::QoS(10).deadline(2s), rclcpp::QoS(10).deadline(1s));
  CHECK(deadline.compatibility == rclcpp::QoSCompatibility::Error);

  conformance::section("SerializedMessage / Serialization");
  std_msgs::msg::String text;
  text.data = "hello serialized";
  rclcpp::Serialization<std_msgs::msg::String> serialization;
  rclcpp::SerializedMessage serialized;
  serialization.serialize_message(&text, &serialized);
  CHECK(serialized.size() > text.data.size());
  CHECK(serialized.capacity() >= serialized.size());
  auto &raw = serialized.get_rcl_serialized_message();
  CHECK(raw.buffer_length == serialized.size());
  CHECK(raw.buffer_capacity >= raw.buffer_length);
  CHECK(raw.buffer != nullptr);
  std_msgs::msg::String back;
  serialization.deserialize_message(&serialized, &back);
  CHECK(back.data == text.data);
  rclcpp::SerializedMessage copy(serialized);
  CHECK(copy.size() == serialized.size());
  CHECK(std::memcmp(copy.get_rcl_serialized_message().buffer, raw.buffer, raw.buffer_length) == 0);
  rclcpp::SerializedMessage reserved(16);
  CHECK(reserved.capacity() == 16);
  CHECK(reserved.size() == 0);
  reserved.reserve(64);
  CHECK(reserved.capacity() >= 64);
  rclcpp::SerializedMessage moved(std::move(copy));
  CHECK(moved.size() == serialized.size());
  auto released = moved.release_rcl_serialized_message();
  CHECK(released.buffer != nullptr);
  CHECK(moved.size() == 0);
  rclcpp::SerializedMessage adopt(std::move(released));
  CHECK(adopt.size() == serialized.size());

  conformance::section("MessageInfo");
  auto node = std::make_shared<rclcpp::Node>("qos_node_" + suffix);
  auto pub = node->create_publisher<std_msgs::msg::String>("qos_info_" + suffix, 10);
  std::atomic<bool> got{false};
  rmw_message_info_t info{};
  auto sub = node->create_subscription<std_msgs::msg::String>(
      "qos_info_" + suffix, 10, [&](std_msgs::msg::String::ConstSharedPtr, const rclcpp::MessageInfo &mi) {
        if (got) return;
        info = mi.get_rmw_message_info();
        got = true;
      });
  CHECK(conformance::spin_until(node, [&] {
    pub->publish(text);
    return got.load();
  }));
  CHECK(info.source_timestamp > 0);
  CHECK(info.received_timestamp > 0);
  CHECK(info.received_timestamp >= info.source_timestamp - 1000000000LL);
  // (A default-constructed rclcpp::MessageInfo leaves its rmw_message_info_t uninitialized in rclcpp,
  // so its fields are not checked.)

  conformance::section("history depth as an integer");
  {
    // create_publisher / create_subscription take the depth as any integer (rclcpp: QoS(size_t) is
    // implicit), with every callback form.
    using Color = std_msgs::msg::ColorRGBA;
    const std::string topic = "qos_depth_" + suffix;
    const int depth = 10;
    const size_t unsigned_depth = 5;
    const long long_depth = 3;
    std::atomic<int> shared{0}, const_shared{0}, reference{0}, unique{0}, with_info{0};
    auto p1 = node->create_publisher<Color>(topic, 10);
    auto p2 = node->create_publisher<Color>(topic, depth);
    auto s1 = node->create_subscription<Color>(topic, 10, [&](Color::SharedPtr) { ++shared; });
    auto s2 = node->create_subscription<Color>(topic, depth, [&](Color::ConstSharedPtr) { ++const_shared; });
    auto s3 = node->create_subscription<Color>(topic, unsigned_depth, [&](const Color &) { ++reference; });
    auto s4 = node->create_subscription<Color>(topic, long_depth, [&](Color::UniquePtr) { ++unique; });
    auto s5 = node->create_subscription<Color>(topic, 1, [&](const Color &, const rclcpp::MessageInfo &) { ++with_info; });
    CHECK(s1->get_topic_name() == std::string("/") + topic);
    Color color;
    color.r = 1.f;
    CHECK(conformance::spin_until(node, [&] {
      p1->publish(color);
      p2->publish(color);
      return shared > 0 && const_shared > 0 && reference > 0 && unique > 0 && with_info > 0;
    }));
  }

  rclcpp::shutdown();
  return conformance::finish();
}
