/**
 * @file test_zero_copy.cpp
 * @brief Test transport fast path with normal ROS-compatible publish API.
 *
 * Covers: normal Publisher::publish(const T&) and subscription callbacks.
 *
 * Supported backends: FastDDS, CycloneDDS, vsomeip
 */
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <memory>
#include <thread>
#include <sys/resource.h>

#include "rclcpp/rclcpp.hpp"
#include "fixedsized_msgs/msg/fixed_image360p_yuy2.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/int32.hpp"

using namespace std::chrono_literals;

// LWRCL turns Zenoh shared memory on only when locked memory is unlimited.
static bool zenoh_shared_memory() {
#if defined(LWRCL_BACKEND_ZENOH)
  struct rlimit limit{};
  return getrlimit(RLIMIT_MEMLOCK, &limit) == 0 && limit.rlim_max == RLIM_INFINITY;
#else
  return true;
#endif
}

class TransportFastPathTest : public ::testing::Test {
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

TEST_F(TransportFastPathTest, NormalPublishReceivesImage) {
  auto node = rclcpp::Node::make_shared("transport_fast_path_test");

  rclcpp::SensorDataQoS qos;

  std::atomic<int> received{0};
  uint32_t rx_width = 0;
  uint8_t rx_first_byte = 0;

  auto sub = node->create_subscription<sensor_msgs::msg::Image>(
      "transport_fast_path_image", qos,
      [&](sensor_msgs::msg::Image::SharedPtr msg) {
        rx_width = msg->width;
        if (!msg->data.empty()) {
          rx_first_byte = msg->data[0];
        }
        received++;
      });

  auto pub = node->create_publisher<sensor_msgs::msg::Image>(
      "transport_fast_path_image", qos);

  auto discovery_deadline = std::chrono::steady_clock::now() + 5s;
  while ((pub->get_subscription_count() == 0 || sub->get_publisher_count() == 0) &&
         std::chrono::steady_clock::now() < discovery_deadline) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(50ms);
  }

  ASSERT_GT(pub->get_subscription_count(), 0);
  ASSERT_GT(sub->get_publisher_count(), 0);

  sensor_msgs::msg::Image msg;
  msg.header.stamp.sec = 42;
  msg.width = 320;
  msg.height = 240;
  msg.encoding = "rgb8";
  msg.step = 320 * 3;
  msg.data.resize(320 * 240 * 3, 0);
  msg.data[0] = 0x24;

  pub->publish(msg);

  auto deadline = std::chrono::steady_clock::now() + 5s;
  while (received.load() == 0 && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(50ms);
  }

  EXPECT_GE(received.load(), 1);
  EXPECT_EQ(rx_width, 320u);
  EXPECT_EQ(rx_first_byte, 0x24u);
}

#if defined(LWRCL_BACKEND_RTIDDS)
TEST_F(TransportFastPathTest, NativeWriterLoanForFixedSizeRosType) {
  auto node = rclcpp::Node::make_shared("rti_native_writer_loan_test");
  auto pub = node->create_publisher<std_msgs::msg::Int32>(
      "rti_native_writer_loan", rclcpp::QoS(1));

  ASSERT_TRUE(pub->is_native_loan_supported());
  auto loan = pub->borrow_loaned_message();
  ASSERT_TRUE(loan.is_valid());
  EXPECT_TRUE(loan.is_loaned());
  loan->data = 42;

  EXPECT_NO_THROW(pub->publish(std::move(loan)));
  EXPECT_FALSE(loan.is_valid());
}

TEST_F(TransportFastPathTest, VariableSizeRosTypeUsesSafeFallback) {
  auto node = rclcpp::Node::make_shared("rti_variable_writer_loan_test");
  auto pub = node->create_publisher<sensor_msgs::msg::Image>(
      "rti_variable_writer_loan", rclcpp::QoS(1));

  EXPECT_FALSE(pub->is_native_loan_supported());
  auto loan = pub->borrow_loaned_message();
  ASSERT_TRUE(loan.is_valid());
  EXPECT_FALSE(loan.is_loaned());
}
#endif

#if defined(LWRCL_BACKEND_ZENOH) || defined(LWRCL_BACKEND_FASTDDS) || defined(LWRCL_BACKEND_CYCLONEDDS)
// Every fixed-size type loans shared memory, not only fixedsized_msgs. The
// first loan may come from the heap while the backend sets up shared memory.
template <class Msg, class Fill, class Check>
static void loan_round_trip(const std::string &topic, Fill fill, Check check)
{
  auto node = rclcpp::Node::make_shared("fixed_size_loan_" + topic);
  std::atomic<int> received{0};
  bool matched = false;
  auto sub = node->create_subscription<Msg>(topic, rclcpp::QoS(1),
      [&](typename Msg::SharedPtr msg) { matched = check(*msg); received++; });
  auto pub = node->create_publisher<Msg>(topic, rclcpp::QoS(1));
  ASSERT_TRUE(pub->can_loan_messages());

  auto deadline = std::chrono::steady_clock::now() + 5s;
  while ((pub->get_subscription_count() == 0 || sub->get_publisher_count() == 0) &&
         std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(50ms);
  }
  bool loaned = false;
  deadline = std::chrono::steady_clock::now() + 5s;
  while (!loaned && std::chrono::steady_clock::now() < deadline) {
    auto loan = pub->borrow_loaned_message();
    ASSERT_TRUE(loan.is_valid());
    loaned = loan.is_loaned();
    fill(*loan);
    pub->publish(std::move(loan));
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(50ms);
  }
#if !defined(LWRCL_BACKEND_CYCLONEDDS)  // CycloneDDS loans shared memory only with iceoryx.
  EXPECT_TRUE(loaned);
#endif
  received = 0;
  deadline = std::chrono::steady_clock::now() + 5s;
  while (received.load() == 0 && std::chrono::steady_clock::now() < deadline) {
    auto loan = pub->borrow_loaned_message();
    fill(*loan);
    pub->publish(std::move(loan));
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(50ms);
  }
  EXPECT_GE(received.load(), 1);
  EXPECT_TRUE(matched);
}

TEST_F(TransportFastPathTest, FixedSizeRosTypeLoans) {
  if (!zenoh_shared_memory()) GTEST_SKIP() << "locked memory is limited: Zenoh shared memory is off";
  using Vector3 = geometry_msgs::msg::Vector3;
  loan_round_trip<Vector3>("fixed_vector3",
      [](Vector3 &v) { v.x = 1.5; v.y = -2.0; v.z = 3.25; },
      [](const Vector3 &v) { return v.x == 1.5 && v.y == -2.0 && v.z == 3.25; });
}

TEST_F(TransportFastPathTest, FixedSizeImageLoans) {
  if (!zenoh_shared_memory()) GTEST_SKIP() << "locked memory is limited: Zenoh shared memory is off";
  using Frame = fixedsized_msgs::msg::FixedImage360pYuy2;
  loan_round_trip<Frame>("fixed_yuy2",
      [](Frame &f) { f.width = 640; f.height = 360; f.step = 1280; f.data.front() = 17; f.data.back() = 233; },
      [](const Frame &f) { return f.width == 640u && f.data.front() == 17 && f.data.back() == 233; });
}

#if !defined(LWRCL_BACKEND_CYCLONEDDS)  // CycloneDDS falls back to a heap loan.
TEST_F(TransportFastPathTest, VariableSizeRosTypeDoesNotLoan) {
  auto node = rclcpp::Node::make_shared("variable_size_loan");
  auto pub = node->create_publisher<sensor_msgs::msg::Image>("variable_image", rclcpp::QoS(1));
  EXPECT_FALSE(pub->can_loan_messages());
}
#endif
#endif

// rclcpp callbacks may take the sample's MessageInfo on every backend. On Zenoh
// it tells whether a peer on this host delivered the sample through shared memory.
TEST_F(TransportFastPathTest, MessageInfoCallbackReportsDeliveryPath) {
  using Image = sensor_msgs::msg::Image;
  auto node = rclcpp::Node::make_shared("message_info_callback");
  std::atomic<int> received{0}, shared{0};
  bool intact = true;
  auto sub = node->create_subscription<Image>("message_info_image", rclcpp::QoS(1),
      [&](std::shared_ptr<const Image> msg, const rclcpp::MessageInfo &info) {
        intact = intact && msg->width == 640 && msg->data.size() == 640 * 360 * 2 &&
                 msg->data.front() == 7 && msg->data.back() == 9;
        if (info.delivery_path == lwrcl::DeliveryPath::SharedMemory) shared++;
        received++;
      });
  auto pub = node->create_publisher<Image>("message_info_image", rclcpp::QoS(1));
  Image msg;
  msg.width = 640; msg.height = 360; msg.step = 1280; msg.encoding = "yuv422_yuy2";
  msg.data.assign(640 * 360 * 2, 0);
  msg.data.front() = 7; msg.data.back() = 9;
  auto deadline = std::chrono::steady_clock::now() + 5s;
  while ((pub->get_subscription_count() == 0 || sub->get_publisher_count() == 0) &&
         std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(50ms);
  }
  deadline = std::chrono::steady_clock::now() + 5s;
  const bool expect_shared = zenoh_shared_memory();
#if defined(LWRCL_BACKEND_ZENOH)
  auto &awaited = expect_shared ? shared : received;
#else
  auto &awaited = received;
#endif
  while (awaited.load() == 0 && std::chrono::steady_clock::now() < deadline) {
    pub->publish(msg);
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(50ms);
  }
  EXPECT_GE(received.load(), 1);
  EXPECT_TRUE(intact);
#if defined(LWRCL_BACKEND_ZENOH)
  if (expect_shared) EXPECT_GE(shared.load(), 1);
  else EXPECT_EQ(shared.load(), 0);
#endif
}
