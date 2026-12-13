/**
 * @file test_pubsub_string.cpp
 * @brief Test: Publisher and Subscriber with std_msgs::String
 *
 * Covers: create_publisher, create_subscription, publish(shared_ptr),
 *         publish(const T&), subscriber callback, get_subscriber_count,
 *         get_publisher_count
 */
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <memory>
#include <future>
#include <vector>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class PubSubStringTest : public ::testing::Test {
protected:
  void SetUp() override {
    rclcpp::init(0, nullptr);
  }
  void TearDown() override {
    rclcpp::shutdown();
  }
};

TEST_F(PubSubStringTest, PublishAndReceiveSharedPtr) {
  auto node = rclcpp::Node::make_shared("test_pubsub_string");

  auto pub = node->create_publisher<std_msgs::msg::String>("test_topic_str", 10);
  ASSERT_TRUE(pub != nullptr);

  std::atomic<int> received{0};
  std::string last_msg;
  auto sub = node->create_subscription<std_msgs::msg::String>(
      "test_topic_str", 10,
      [&](std_msgs::msg::String::SharedPtr msg) {
        last_msg = msg->data;
        received++;
      });
  ASSERT_TRUE(sub != nullptr);

  // Allow discovery
  std::this_thread::sleep_for(1s);

  auto msg = std::make_shared<std_msgs::msg::String>();
  msg->data = "hello_gtest";

  auto deadline = std::chrono::steady_clock::now() + 5s;
  while (received.load() == 0 && std::chrono::steady_clock::now() < deadline) {
    pub->publish(msg);
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(50ms);
  }

  EXPECT_GE(received.load(), 1);
  EXPECT_EQ(last_msg, "hello_gtest");
}

TEST_F(PubSubStringTest, PublishConstRef) {
  auto node = rclcpp::Node::make_shared("test_pubsub_constref");

  auto pub = node->create_publisher<std_msgs::msg::String>("test_topic_constref", 10);

  std::atomic<int> received{0};
  auto sub = node->create_subscription<std_msgs::msg::String>(
      "test_topic_constref", 10,
      [&](std_msgs::msg::String::SharedPtr) { received++; });

  std::this_thread::sleep_for(1s);

  std_msgs::msg::String msg;
  msg.data = "const_ref_test";

  auto deadline = std::chrono::steady_clock::now() + 5s;
  while (received.load() == 0 && std::chrono::steady_clock::now() < deadline) {
    pub->publish(msg);
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(50ms);
  }

  EXPECT_GE(received.load(), 1);
}

TEST_F(PubSubStringTest, SubscriberAndPublisherCount) {
  auto node = rclcpp::Node::make_shared("test_counts");

  auto pub = node->create_publisher<std_msgs::msg::String>("test_topic_count", 10);
  auto sub = node->create_subscription<std_msgs::msg::String>(
      "test_topic_count", 10,
      [](std_msgs::msg::String::SharedPtr) {});

  auto deadline = std::chrono::steady_clock::now() + 5s;
  while ((pub->get_subscriber_count() < 1 || sub->get_publisher_count() < 1) &&
         std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(50ms);
  }

  EXPECT_GE(pub->get_subscriber_count(), 1);
  EXPECT_GE(sub->get_publisher_count(), 1);
}

#ifdef LWRCL_NATIVE_RUNTIME
TEST_F(PubSubStringTest, NativeBurstsStayOrderedOnTheExecutorThread) {
  using Message = std_msgs::msg::String;
  constexpr int count = 4096;
  auto node = rclcpp::Node::make_shared("native_string_burst");
  auto writer = node->create_publisher<Message>("native_string_burst", count);
  std::promise<void> drained;
  auto done = drained.get_future();
  std::vector<int> seen;
  seen.reserve(count);
  const auto producer = std::this_thread::get_id();
  auto reader = node->create_subscription<Message>(
      "native_string_burst", count,
      [&](Message::ConstSharedPtr message, const rclcpp::MessageInfo &info) {
        EXPECT_NE(std::this_thread::get_id(), producer);
        EXPECT_TRUE(info.from_intra_process);
        EXPECT_EQ(info.sequence_number, seen.size() + 1);
        seen.push_back(std::stoi(message->data));
        if (seen.size() == count) drained.set_value();
      });

  // Build a backlog before starting the executor, then publish concurrently.
  auto send = [&](int n) {
    auto message = std::make_unique<Message>();
    message->data = std::to_string(n);
    writer->publish(std::move(message));
  };
  for (int i = 0; i < count / 2; ++i) send(i);
  std::thread spin([&] { rclcpp::spin(node); });
  for (int i = count / 2; i < count; ++i) send(i);
  const auto status = done.wait_for(5s);
  rclcpp::shutdown();
  spin.join();
  ASSERT_EQ(status, std::future_status::ready);
  ASSERT_EQ(seen.size(), count);
  for (int i = 0; i < count; ++i) ASSERT_EQ(seen[i], i);
}
#endif
