// Serialized and generic topics: create_subscription<T> with SerializedMessage callbacks,
// Publisher<T>::publish(const SerializedMessage &), rclcpp::Serialization<T>, and
// create_generic_publisher / create_generic_subscription by type name (CDR on the wire).
// LWRCL Native carries typed samples only: its create_generic_* throw, which is checked instead.
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include "conformance.hpp"
#include "rclcpp/serialization.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;
using String = std_msgs::msg::String;

#if defined(LWRCL_NATIVE_IPC) && !defined(CONFORMANCE_REAL_RCLCPP)
#define CONFORMANCE_NO_GENERIC 1
#endif

namespace
{
std::string decode(const rclcpp::SerializedMessage &serialized)
{
  rclcpp::Serialization<String> serialization;
  String out;
  serialization.deserialize_message(&serialized, &out);
  return out.data;
}

// Publishes with send() every 50 ms until done() holds (discovery may take a moment).
template <typename NodePtr, typename Send, typename Done>
bool publish_until(const NodePtr &node, Send send, Done done)
{
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (std::chrono::steady_clock::now() < deadline)
  {
    send();
    if (conformance::spin_until(node, done, 50ms)) return true;
  }
  return done();
}
} // namespace

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  const std::string suffix = conformance::unique_suffix();
  auto node = std::make_shared<rclcpp::Node>("generic_" + suffix);
  const std::string topic = "/conformance_generic_" + suffix;

  conformance::section("Serialization<T>");
  {
    rclcpp::Serialization<String> serialization;
    String msg;
    msg.data = "round trip";
    rclcpp::SerializedMessage serialized;
    serialization.serialize_message(&msg, &serialized);
    CHECK(serialized.size() >= 4 + 4 + msg.data.size());
    CHECK(decode(serialized) == "round trip");
  }

  conformance::section("typed subscription with SerializedMessage callback");
  {
    std::mutex mutex;
    std::string raw_text, typed_text;
    auto raw_sub = node->create_subscription<String>(
        topic + "_typed", 10, [&](std::shared_ptr<const rclcpp::SerializedMessage> msg) {
          std::lock_guard<std::mutex> lock(mutex);
          raw_text = decode(*msg);
        });
    auto typed_sub = node->create_subscription<String>(topic + "_typed", 10, [&](const String &msg) {
      std::lock_guard<std::mutex> lock(mutex);
      typed_text = msg.data;
    });
    auto pub = node->create_publisher<String>(topic + "_typed", 10);
    String msg;
    msg.data = "typed sample";
    CHECK(publish_until(node, [&] { pub->publish(msg); }, [&] {
      std::lock_guard<std::mutex> lock(mutex);
      return raw_text == "typed sample";
    }));

    // Publisher<T>::publish(const SerializedMessage &)
    rclcpp::Serialization<String> serialization;
    String raw_msg;
    raw_msg.data = "from bytes";
    rclcpp::SerializedMessage serialized;
    serialization.serialize_message(&raw_msg, &serialized);
    CHECK(publish_until(node, [&] { pub->publish(serialized); }, [&] {
      std::lock_guard<std::mutex> lock(mutex);
      return typed_text == "from bytes" && raw_text == "from bytes";
    }));
  }

  conformance::section("generic publisher and subscription");
#ifdef CONFORMANCE_NO_GENERIC
  CHECK_THROWS(node->create_generic_publisher(topic, "std_msgs/msg/String", rclcpp::QoS(10)), std::runtime_error);
  CHECK_THROWS(node->create_generic_subscription(topic, "std_msgs/msg/String", rclcpp::QoS(10),
                                                 [](std::shared_ptr<const rclcpp::SerializedMessage>) {}),
               std::runtime_error);
#else
  {
    std::mutex mutex;
    std::string generic_text, typed_text;
    std::atomic<size_t> generic_size{0};
    std::shared_ptr<rclcpp::GenericSubscription> generic_sub = node->create_generic_subscription(
        topic, "std_msgs/msg/String", rclcpp::QoS(10),
        [&](std::shared_ptr<const rclcpp::SerializedMessage> msg) {
          std::lock_guard<std::mutex> lock(mutex);
          generic_text = decode(*msg);
          generic_size = msg->size();
        });
    auto typed_sub = node->create_subscription<String>(topic, 10, [&](const String &msg) {
      std::lock_guard<std::mutex> lock(mutex);
      typed_text = msg.data;
    });
    std::shared_ptr<rclcpp::GenericPublisher> generic_pub =
        node->create_generic_publisher(topic, "std_msgs/msg/String", rclcpp::QoS(10));
    CHECK(generic_pub->get_topic_name() == topic);
    CHECK(generic_sub->get_topic_name() == topic);

    rclcpp::Serialization<String> serialization;
    String msg;
    msg.data = "generic sample";
    rclcpp::SerializedMessage serialized;
    serialization.serialize_message(&msg, &serialized);
    CHECK(publish_until(node, [&] { generic_pub->publish(serialized); }, [&] {
      std::lock_guard<std::mutex> lock(mutex);
      return generic_text == "generic sample" && typed_text == "generic sample";
    }));
    CHECK(generic_size.load() == serialized.size());
    CHECK(generic_pub->get_subscription_count() >= 2);

    // A typed publisher reaches the generic subscription.
    auto typed_pub = node->create_publisher<String>(topic, 10);
    String typed_msg;
    typed_msg.data = "typed to generic";
    CHECK(publish_until(node, [&] { typed_pub->publish(typed_msg); }, [&] {
      std::lock_guard<std::mutex> lock(mutex);
      return generic_text == "typed to generic";
    }));
    CHECK(generic_sub->get_publisher_count() >= 2);
  }
#endif

  rclcpp::shutdown();
  return conformance::finish();
}
