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
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <future>
#include <stdexcept>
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

#if defined(LWRCL_BACKEND_CYCLONEDDS) || defined(LWRCL_BACKEND_FASTDDS)
TEST_F(PubSubStringTest, CallbackCanCreatePublisherDuringSpinHandoff) {
  using Message = std_msgs::msg::String;
  std::promise<void> entered, release;
  auto started = entered.get_future();
  auto proceed = release.get_future().share();
  std::promise<bool> created;
  auto result = created.get_future();
  auto node = rclcpp::Node::make_shared("test_spin_handoff");
  auto pub = node->create_publisher<Message>("handoff_input", 10);
  auto sub = node->create_subscription<Message>("handoff_input", 10,
      [&, weak = std::weak_ptr<rclcpp::Node>(node)](Message::SharedPtr) {
        entered.set_value();
        proceed.wait();
        try {
          auto owner = weak.lock();
          created.set_value(owner && owner->create_publisher<Message>("handoff_output", 10));
        } catch (...) {
          created.set_exception(std::current_exception());
        }
      });
  // Subscriptions are prepended. The idle reader is attached first, so its
  // extra reference signals that spin has started syncing the subscription list.
  auto marker = node->create_subscription<Message>("handoff_marker", 10, [](Message::SharedPtr) {});
  const auto owners = marker.use_count();
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (pub->get_subscriber_count() == 0 && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(10ms);
  ASSERT_GT(pub->get_subscriber_count(), 0);
  pub->publish(Message{});
  if (started.wait_for(5s) != std::future_status::ready) {
    release.set_value();
    FAIL() << "DDS background callback did not start";
  }

  // spin joins the background reader before switching to the unified WaitSet.
  // If it holds the entity list mutex, the callback can never register its writer.
  std::thread spinner([&] { rclcpp::spin(node); });
  const auto attach_deadline = std::chrono::steady_clock::now() + 5s;
  while (marker.use_count() == owners && std::chrono::steady_clock::now() < attach_deadline)
    std::this_thread::sleep_for(1ms);
  EXPECT_GT(marker.use_count(), owners);
  release.set_value();
  if (result.wait_for(5s) != std::future_status::ready) {
    std::fputs("Callback blocked creating publisher during DDS spin handoff\n", stderr);
    // Neither thread can be joined on regression. Bound the failure time.
    std::_Exit(1);
  }
  rclcpp::shutdown();
  spinner.join();
  EXPECT_TRUE(result.get());
}
#endif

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

#if defined(LWRCL_BACKEND_CYCLONEDDS) || defined(LWRCL_BACKEND_FASTDDS)
TEST_F(PubSubStringTest, RecursiveSpinDefersOtherReadersOnTheSameNode) {
  using Message = std_msgs::msg::String;
  auto node = rclcpp::Node::make_shared("recursive_spin_readers");
  auto input = node->create_publisher<Message>("recursive_input", 10);
  auto output = node->create_publisher<Message>("recursive_output", 10);
  std::atomic<bool> returned{false};
  std::promise<bool> done;
  auto result = done.get_future();
  auto first = node->create_subscription<Message>("recursive_input", 10, [&](Message::SharedPtr) {
    output->publish(Message{});
    rclcpp::spin_some(node);
    returned.store(true);
  });
  auto second = node->create_subscription<Message>("recursive_output", 10, [&](Message::SharedPtr) {
    done.set_value(returned.load());
  });
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while ((!input->get_subscriber_count() || !output->get_subscriber_count()) &&
         std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(10ms);
  ASSERT_GT(input->get_subscriber_count(), 0);
  ASSERT_GT(output->get_subscriber_count(), 0);
  // A timer publishes after spin has handed both readers to the unified wait set.
  auto timer = node->create_wall_timer(100ms, [&] {
    if (!returned.load()) input->publish(Message{});
  });
  std::thread spinner([&] { rclcpp::spin(node); });
  if (result.wait_for(3s) != std::future_status::ready) {
    std::fputs("Recursive spin blocked another DDS reader\n", stderr);
    std::_Exit(1);
  }
  rclcpp::shutdown();
  spinner.join();
  EXPECT_TRUE(result.get());
}
#endif

#if defined(LWRCL_BACKEND_CYCLONEDDS)
TEST_F(PubSubStringTest, BatchKeepsOrderAcrossExceptionAndDispose) {
  using Message = std_msgs::msg::String;
  auto node = rclcpp::Node::make_shared("test_batch_order");
  auto pub = node->create_publisher<Message>("batch_order", 64);
  std::vector<std::string> seen;
  auto sub = node->create_subscription<Message>("batch_order", 64, [&](Message::SharedPtr msg) {
    seen.push_back(msg->data);
    if (msg->data == "1") throw std::runtime_error("intentional callback failure");
  });
  // Hand dispatch to this thread so that messages queue before the first take.
  dds::core::cond::WaitSet ws;
  sub->add_to_waitset(ws);
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (!pub->get_subscriber_count() && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(10ms);
  ASSERT_GT(pub->get_subscriber_count(), 0);
  auto drain = [&](size_t count) {
    const auto end = std::chrono::steady_clock::now() + 3s;
    while (seen.size() < count && std::chrono::steady_clock::now() < end) {
      if (!sub->invoke_if_data()) std::this_thread::sleep_for(1ms);
    }
  };
  Message msg;
  for (int i = 0; i < 32; ++i) {
    msg.data = std::to_string(i);
    pub->publish(msg);
  }
  drain(32);
  pub->get_writer()->dispose_instance(msg);
  msg.data = "resumed";
  pub->publish(msg);
  drain(33);
  sub->detach_from_waitset(ws);
  ASSERT_EQ(seen.size(), 33u);
  for (int i = 0; i < 32; ++i) EXPECT_EQ(seen[i], std::to_string(i));
  EXPECT_EQ(seen.back(), "resumed");
}
#endif
