/**
 * @file test_zenoh_compat.cpp
 * @brief Verify rmw_zenoh_cpp (ROS 2 Jazzy) wire-protocol compatibility
 */
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <zenoh.hxx>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class ZenohCompatTest : public ::testing::Test {
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

TEST_F(ZenohCompatTest, PublishesExactRos2KeyExprAndAttachment) {
  auto node = rclcpp::Node::make_shared(0, "zenoh_compat_pub", "/");
  auto pub = node->create_publisher<std_msgs::msg::String>("/chatter", 10);

  const std::string expected_key =
      "0/chatter/std_msgs::msg::dds_::String_/"
      "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18";

  std::atomic<bool> got_sample{false};
  std::atomic<bool> got_attachment{false};
  std::atomic<size_t> payload_size{0};
  std::atomic<size_t> att_size{0};
  std::string decoded;

  auto cfg = zenoh::Config::create_default();
  auto raw_session = zenoh::Session::open(std::move(cfg));
  auto raw_sub = raw_session.declare_subscriber(
      zenoh::KeyExpr(expected_key),
      [&](const zenoh::Sample &sample) {
        auto v = sample.get_payload().as_vector();
        payload_size.store(v.size());
        if (v.size() >= 4) {
          lwrcl::SerializedMessage sm(v.size());
          auto &raw = sm.get_rcl_serialized_message();
          std::memcpy(raw.buffer, v.data(), v.size());
          raw.length = v.size();
          std_msgs::msg::String msg;
          lwrcl::Serialization<std_msgs::msg::String>::deserialize_message(&sm, &msg);
          decoded = msg.data;
        }
        if (auto att = sample.get_attachment()) {
          auto att_bytes = att->get().as_vector();
          att_size.store(att_bytes.size());
          if (att_bytes.size() == 33) {
            lwrcl::zenoh_compat::AttachmentData parsed(att->get());
            if (parsed.source_timestamp() > 0) {
              got_attachment.store(true);
            }
          }
        }
        got_sample.store(true);
      },
      zenoh::closures::none);

  auto deadline = std::chrono::steady_clock::now() + 5s;
  std_msgs::msg::String msg;
  msg.data = "hello_rmw_zenoh";
  while (!got_sample.load() && std::chrono::steady_clock::now() < deadline) {
    pub->publish(msg);
    std::this_thread::sleep_for(50ms);
  }

  EXPECT_TRUE(got_sample.load());
  EXPECT_TRUE(got_attachment.load());
  EXPECT_EQ(att_size.load(), 33u);
  EXPECT_GT(payload_size.load(), 4u);
  EXPECT_EQ(decoded, "hello_rmw_zenoh");
}

TEST_F(ZenohCompatTest, ReceivesFromRawRmwZenohPublisher) {
  auto node = rclcpp::Node::make_shared(0, "zenoh_compat_sub", "/");
  std::atomic<bool> received{false};
  std::string received_data;
  auto sub = node->create_subscription<std_msgs::msg::String>(
      "/chatter_in", 10,
      [&](std_msgs::msg::String::SharedPtr msg) {
        received_data = msg->data;
        received.store(true);
      });

  std::thread spin_thread([&node]() { rclcpp::spin(node); });

  const std::string key =
      "0/chatter_in/std_msgs::msg::dds_::String_/"
      "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18";

  auto cfg = zenoh::Config::create_default();
  auto raw_session = zenoh::Session::open(std::move(cfg));
  auto raw_pub = raw_session.declare_publisher(zenoh::KeyExpr(key));

  std_msgs::msg::String msg;
  msg.data = "from_rmw_zenoh";
  lwrcl::SerializedMessage sm;
  lwrcl::Serialization<std_msgs::msg::String>::serialize_message(&msg, &sm);
  const auto &raw = sm.get_rcl_serialized_message();
  std::vector<uint8_t> buf(raw.buffer, raw.buffer + raw.length);

  std::array<uint8_t, 16> gid{};
  gid[0] = 0x42;
  lwrcl::zenoh_compat::AttachmentData att(1, 123456789LL, gid);

  auto deadline = std::chrono::steady_clock::now() + 5s;
  while (!received.load() && std::chrono::steady_clock::now() < deadline) {
    zenoh::Publisher::PutOptions opts;
    opts.attachment = att.serialize_to_zbytes();
    raw_pub.put(zenoh::Bytes(buf), std::move(opts));
    std::this_thread::sleep_for(50ms);
  }

  node->stop_spin();
  spin_thread.join();

  EXPECT_TRUE(received.load());
  EXPECT_EQ(received_data, "from_rmw_zenoh");
}
