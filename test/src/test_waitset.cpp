/**
 * @file test_waitset.cpp
 * @brief Test: WaitSet with subscription polling
 *
 * Covers: WaitSet, WaitResult, WaitResultKind, wait_for, add_subscription,
 *         Subscription::take, Subscription::has_message
 */
#include <gtest/gtest.h>
#include <chrono>
#include <future>
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class WaitSetTest : public ::testing::Test {
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

TEST_F(WaitSetTest, WaitSetReady) {
  auto node = rclcpp::Node::make_shared("test_waitset");

  auto pub = node->create_publisher<std_msgs::msg::String>("waitset_topic", 10);
  auto sub = node->create_subscription<std_msgs::msg::String>(
      "waitset_topic", 10,
      [](std_msgs::msg::String::SharedPtr) {});

  rclcpp::WaitSet ws;
  ws.add_subscription(sub);

  // Wait for discovery
  std::this_thread::sleep_for(1s);

  // Publish
  auto msg = std_msgs::msg::String();
  msg.data = "waitset_data";
  pub->publish(msg);

  // Wait on the WaitSet
  auto result = ws.wait(3s);
  EXPECT_TRUE(result.kind() == rclcpp::WaitResultKind::Ready);

  // Take the message
  std_msgs::msg::String out;
  rclcpp::MessageInfo info;
  bool taken = sub->take(out, info);
  EXPECT_TRUE(taken);
  EXPECT_EQ(out.data, "waitset_data");
}

TEST_F(WaitSetTest, WaitSetTimeout) {
  auto node = rclcpp::Node::make_shared("test_waitset_to");

  auto sub = node->create_subscription<std_msgs::msg::String>(
      "waitset_empty_topic", 10,
      [](std_msgs::msg::String::SharedPtr) {});

  rclcpp::WaitSet ws;
  ws.add_subscription(sub);

  auto result = ws.wait(500ms);
  EXPECT_TRUE(result.kind() == rclcpp::WaitResultKind::Timeout);
}

#if defined(LWRCL_BACKEND_CYCLONEDDS) || defined(LWRCL_BACKEND_FASTDDS)
TEST_F(WaitSetTest, CallbackCanTakeLoanAndShutDownItsOwnNode) {
  using Message = std_msgs::msg::String;
  auto node = rclcpp::Node::make_shared("test_waitset_callback_shutdown");
  auto pub = node->create_publisher<Message>("waitset_callback_shutdown", 10);
  auto done = std::make_shared<std::promise<void>>();
  auto completed = done->get_future();
  auto weak_sub = std::make_shared<std::weak_ptr<lwrcl::Subscription<Message>>>();
  auto sub = node->create_subscription<Message>(
      "waitset_callback_shutdown", 10,
      [weak_sub, done, owner = std::weak_ptr<rclcpp::Node>(node)](Message::SharedPtr) {
        auto current = weak_sub->lock();
        auto parent = owner.lock();
        if (!current || !parent) return;
        lwrcl::LoanedSubscriptionMessage<Message> loan;
        current->take_loaned_message(loan);
        current.reset();
        parent->shutdown();
        done->set_value();
      });
  *weak_sub = sub;
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (sub->get_publisher_count() == 0 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_GT(sub->get_publisher_count(), 0);
  sub.reset();  // The node now owns the last reference.
  pub->publish(Message{});
  ASSERT_EQ(completed.wait_for(3s), std::future_status::ready);
  EXPECT_TRUE(weak_sub->expired());
}

TEST_F(WaitSetTest, StoppedReaderDoesNotReportPendingWork) {
  using Message = std_msgs::msg::String;
  auto node = rclcpp::Node::make_shared("test_waitset_stopped_reader");
  auto pub = node->create_publisher<Message>("waitset_stopped_reader", 10);
  auto sub = node->create_subscription<Message>(
      "waitset_stopped_reader", 10, [](Message::SharedPtr) { ADD_FAILURE(); });
  sub->stop();
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (sub->get_publisher_count() == 0 && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(10ms);
  ASSERT_GT(sub->get_publisher_count(), 0);
  pub->publish(Message{});
  EXPECT_FALSE(sub->invoke_if_data());
  EXPECT_FALSE(sub->invoke_if_data());
}

TEST_F(WaitSetTest, UnrepresentableQosDoesNotCreateAnEndpoint) {
  using Message = std_msgs::msg::String;
  auto node = rclcpp::Node::make_shared("test_qos_time_bounds");
  auto qos = rclcpp::QoS(10);
  qos.deadline(RMWDuration{int64_t{1} << 32, 0});
  EXPECT_THROW(node->create_publisher<Message>("invalid_deadline", qos), std::invalid_argument);
  EXPECT_THROW(node->create_subscription<Message>(
      "invalid_deadline", qos, [](Message::SharedPtr) {}), std::invalid_argument);
}
#endif

#if defined(LWRCL_BACKEND_FASTDDS)
TEST_F(WaitSetTest, ReaderLoanOutlivesSubscriptionAndNode) {
  using Message = std_msgs::msg::String;
  lwrcl::LoanedSubscriptionMessage<Message> loan;
  {
    auto node = rclcpp::Node::make_shared("test_outstanding_reader_loan");
    auto sub = node->create_subscription<Message>("outstanding_reader_loan", 10,
        [](Message::SharedPtr) { ADD_FAILURE(); });
    sub->stop();  // Leave samples in DDS for explicit take.
    auto publisher = node->create_publisher<Message>("outstanding_reader_loan", 10);
    auto deadline = std::chrono::steady_clock::now() + 3s;
    while (!sub->get_publisher_count() && std::chrono::steady_clock::now() < deadline)
      std::this_thread::sleep_for(10ms);
    ASSERT_GT(sub->get_publisher_count(), 0);
    Message message;
    message.data = "retained";
    publisher->publish(message);
    auto *reader = sub->get_reader();
    while (!reader->get_unread_count() && std::chrono::steady_clock::now() < deadline)
      std::this_thread::sleep_for(10ms);
    ASSERT_GT(reader->get_unread_count(), 0u);
    std::weak_ptr<void> expired = std::make_shared<int>(42);
    EXPECT_FALSE(loan.take_from(reader, expired));
    ASSERT_TRUE(sub->take_loaned_message(loan));
    node->shutdown();
  }
  EXPECT_EQ(loan->data, "retained");
  loan.release();
  EXPECT_FALSE(loan.is_valid());
}
#endif
