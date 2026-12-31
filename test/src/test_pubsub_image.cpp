/**
 * @file test_pubsub_image.cpp
 * @brief Test: Pub/Sub with sensor_msgs::Image
 *
 * Covers: Large message (Image) publish+subscribe, data integrity check
 */
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

using namespace std::chrono_literals;

class PubSubImageTest : public ::testing::Test {
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

TEST_F(PubSubImageTest, ImagePublishAndReceive) {
  auto node = rclcpp::Node::make_shared("test_image_pubsub");

  auto pub = node->create_publisher<sensor_msgs::msg::Image>("test_image_topic", 10);

  std::mutex rx_mutex;
  std::atomic<int> received{0};
  uint32_t rx_width = 0;
  uint32_t rx_height = 0;
  std::string rx_encoding;
  size_t rx_data_size = 0;
  uint8_t rx_first_byte = 0;
  uint8_t rx_last_byte = 0;

  auto sub = node->create_subscription<sensor_msgs::msg::Image>(
      "test_image_topic", 10,
      [&](sensor_msgs::msg::Image::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(rx_mutex);
        rx_width = msg->width;
        rx_height = msg->height;
        rx_encoding = msg->encoding;
        rx_data_size = msg->data.size();
        if (!msg->data.empty()) {
          rx_first_byte = msg->data.front();
          rx_last_byte = msg->data.back();
        }
        received++;
      });

  // Publish an image
  auto img = std::make_shared<sensor_msgs::msg::Image>();
  img->header.stamp.sec = 1;
  img->header.stamp.nanosec = 0;
  img->header.frame_id = "camera";
  img->height = 480;
  img->width = 640;
  img->encoding = "rgb8";
  img->is_bigendian = false;
  img->step = 640 * 3;
  img->data.resize(640 * 480 * 3, 128);
  img->data.front() = 0x11;
  img->data.back() = 0xEE;

  auto deadline = std::chrono::steady_clock::now() + 8s;
  while (received.load() == 0 && std::chrono::steady_clock::now() < deadline) {
    pub->publish(img);
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(100ms);
  }

  std::lock_guard<std::mutex> lock(rx_mutex);
  EXPECT_GE(received.load(), 1);
  EXPECT_EQ(rx_width, 640u);
  EXPECT_EQ(rx_height, 480u);
  EXPECT_EQ(rx_encoding, "rgb8");
  EXPECT_EQ(rx_data_size, 640u * 480u * 3u);
  EXPECT_EQ(rx_first_byte, 0x11u);
  EXPECT_EQ(rx_last_byte, 0xEEu);
}

TEST_F(PubSubImageTest, RetainedBestEffortImageSurvivesNextFrameAndNode) {
  using Image = sensor_msgs::msg::Image;
  std::mutex mutex;
  std::shared_ptr<const Image> first;
  bool second_received = false;
  {
    auto node = rclcpp::Node::make_shared("test_retained_image");
    auto qos = rclcpp::QoS(10).best_effort();
    auto sub = node->create_subscription<Image>(
        "retained_image", qos, [&](std::shared_ptr<const Image> frame) {
          std::lock_guard<std::mutex> lock(mutex);
          if (!first) first = frame;
          if (frame->header.stamp.sec == 2) second_received = true;
        });
    auto pub = node->create_publisher<Image>("retained_image", qos);
    for (int sequence = 1; sequence <= 2; ++sequence) {
      auto frame = std::make_shared<Image>();
      frame->header.stamp.sec = sequence;
      frame->width = frame->step = 640;
      frame->height = 480;
      frame->encoding = "mono8";
      frame->data.resize(frame->step * frame->height, sequence);
      const auto deadline = std::chrono::steady_clock::now() + 8s;
      bool delivered = false;
      while (!delivered && std::chrono::steady_clock::now() < deadline) {
        pub->publish(frame);
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(20ms);
        std::lock_guard<std::mutex> lock(mutex);
        delivered = sequence == 1 ? first != nullptr : second_received;
      }
      ASSERT_TRUE(delivered);
    }
  }
  std::lock_guard<std::mutex> lock(mutex);
  ASSERT_TRUE(first);
  EXPECT_EQ(first->header.stamp.sec, 1);
  ASSERT_EQ(first->data.size(), 640u * 480u);
  EXPECT_TRUE(std::all_of(first->data.begin(), first->data.end(),
                          [](auto byte) { return byte == 1; }));
}
