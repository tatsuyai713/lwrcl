/**
 * @file test_shm_zero_copy.cpp
 * @brief Test shared-memory fast path with normal ROS-compatible publish API.
 */
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#if defined(LWRCL_BACKEND_CYCLONEDDS)
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#endif

#include "fixedsized_msgs/msg/fixed_image_vga_mono8.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class ShmZeroCopyTest : public ::testing::Test {
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

namespace {

std::string read_file(const std::string& path) {
  std::ifstream file(path.c_str());
  if (!file) {
    return "";
  }
  std::ostringstream out;
  out << file.rdbuf();
  return out.str();
}

bool file_readable(const std::string& path) {
  std::ifstream file(path.c_str());
  return static_cast<bool>(file);
}

std::string env_value(const char* name) {
  const char* value = std::getenv(name);
  return value == nullptr ? std::string() : std::string(value);
}

std::string strip_file_uri(std::string uri) {
  const std::string prefix = "file://";
  if (uri.compare(0, prefix.size(), prefix) == 0) {
    return uri.substr(prefix.size());
  }
  return uri;
}

std::string first_readable_path(const std::vector<std::string>& candidates) {
  for (const auto& candidate : candidates) {
    if (!candidate.empty() && file_readable(candidate)) {
      return candidate;
    }
  }
  return "";
}

#if defined(LWRCL_BACKEND_CYCLONEDDS)
bool roudi_running() {
  const int fd = ::socket(AF_UNIX, SOCK_DGRAM, 0);
  if (fd < 0) {
    return false;
  }
  sockaddr_un addr{};
  addr.sun_family = AF_UNIX;
  const std::string path = "/tmp/roudi";
  path.copy(addr.sun_path, sizeof(addr.sun_path) - 1);
  const bool running = ::connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == 0;
  ::close(fd);
  return running;
}
#endif

}  // namespace

TEST_F(ShmZeroCopyTest, BackendProfileEnablesSharedMemoryFastPath) {
#if defined(LWRCL_BACKEND_FASTDDS)
  const std::string profile = first_readable_path({
      env_value("FASTDDS_DEFAULT_PROFILES_FILE"),
      env_value("FASTRTPS_DEFAULT_PROFILES_FILE"),
      "/opt/fast-dds-libs/etc/fastdds.xml",
      "/opt/fast-dds/fastdds.xml",
      std::string(LWRCL_TEST_SOURCE_DIR) + "/../lwrcl/fastdds/lwrcl/fastdds.xml",
  });
  ASSERT_FALSE(profile.empty()) << "FastDDS profile was not found";

  const std::string xml = read_file(profile);
  ASSERT_FALSE(xml.empty()) << profile;
  EXPECT_NE(xml.find("<type>SHM</type>"), std::string::npos) << profile;
  EXPECT_NE(xml.find("<transport_id>shm_transport</transport_id>"), std::string::npos) << profile;
  EXPECT_NE(xml.find("<transport_id>udpv4_transport</transport_id>"), std::string::npos) << profile;
  EXPECT_EQ(xml.find("<interfaceWhiteList>"), std::string::npos)
      << "localhost-only UDP prevents remote-host fallback: " << profile;
  EXPECT_EQ(xml.find("<address>127.0.0.1</address>"), std::string::npos)
      << "localhost-only UDP prevents remote-host fallback: " << profile;
#elif defined(LWRCL_BACKEND_CYCLONEDDS)
  const std::string profile = first_readable_path({
      strip_file_uri(env_value("CYCLONEDDS_URI")),
      "/opt/cyclonedds-libs/etc/cyclonedds-lwrcl.xml",
      "/opt/cyclonedds/etc/cyclonedds-lwrcl.xml",
      std::string(LWRCL_TEST_SOURCE_DIR) + "/../lwrcl/cyclonedds/lwrcl/cyclonedds-lwrcl.xml",
  });
  ASSERT_FALSE(profile.empty()) << "CycloneDDS SHM profile was not found";

  const std::string xml = read_file(profile);
  ASSERT_FALSE(xml.empty()) << profile;
  const bool has_psmx =
      xml.find("PubSubMessageExchange") != std::string::npos &&
      xml.find("psmx_iox") != std::string::npos;
  const bool has_legacy_shm =
      xml.find("<SharedMemory>") != std::string::npos &&
      xml.find("<Enable>true</Enable>") != std::string::npos;
  EXPECT_TRUE(has_psmx || has_legacy_shm) << profile;
#else
  GTEST_SKIP() << "SHM zero-copy profile test is only defined for FastDDS and CycloneDDS";
#endif
}

TEST_F(ShmZeroCopyTest, NormalPublishReceivesFixedSizeImage) {
  using Image = fixedsized_msgs::msg::FixedImageVgaMono8;

  auto node = rclcpp::Node::make_shared("shm_zero_copy_test");
  rclcpp::SensorDataQoS qos;

  std::mutex rx_mutex;
  std::atomic<int> received{0};
  uint32_t rx_width = 0;
  uint8_t rx_first_byte = 0;

  auto sub = node->create_subscription<Image>(
      "shm_zero_copy_image", qos,
      [&](Image::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(rx_mutex);
        rx_width = msg->width;
        rx_first_byte = msg->data[0];
        received++;
      });

  auto pub = node->create_publisher<Image>("shm_zero_copy_image", qos);

  auto discovery_deadline = std::chrono::steady_clock::now() + 5s;
  while ((pub->get_subscription_count() == 0 || sub->get_publisher_count() == 0) &&
         std::chrono::steady_clock::now() < discovery_deadline) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(50ms);
  }

  ASSERT_GT(pub->get_subscription_count(), 0);
  ASSERT_GT(sub->get_publisher_count(), 0);
  Image msg;
  msg.header.stamp.sec = 123;
  msg.height = 480;
  msg.width = 640;
  msg.encoding.size = 5;
  msg.encoding.data[0] = 'm';
  msg.encoding.data[1] = 'o';
  msg.encoding.data[2] = 'n';
  msg.encoding.data[3] = 'o';
  msg.encoding.data[4] = '8';
  msg.is_bigendian = false;
  msg.step = 640;
  msg.data.fill(0);
  msg.data[0] = 0x42;

  auto receive_deadline = std::chrono::steady_clock::now() + 5s;
  while (received.load() == 0 && std::chrono::steady_clock::now() < receive_deadline) {
    pub->publish(msg);
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(50ms);
  }

  std::lock_guard<std::mutex> lock(rx_mutex);
  EXPECT_GE(received.load(), 1);
  EXPECT_EQ(rx_width, 640u);
  EXPECT_EQ(rx_first_byte, 0x42u);
}

// With RouDi running, a fixed-size type must go through the iceoryx PSMX:
// the writer lends shared-memory samples instead of serializing.
TEST_F(ShmZeroCopyTest, CycloneDdsWriterLoansSharedMemory) {
#if defined(LWRCL_BACKEND_CYCLONEDDS)
  if (!roudi_running()) {
    GTEST_SKIP() << "iceoryx RouDi is not running";
  }
  using Image = fixedsized_msgs::msg::FixedImageVgaMono8;

  auto node = rclcpp::Node::make_shared("shm_loan_test");
  std::atomic<int> received{0};
  auto sub = node->create_subscription<Image>(
      "shm_loan_image", rclcpp::SensorDataQoS(),
      [&](Image::SharedPtr msg) {
        if (msg->data[0] == 0x5a) {
          received++;
        }
      });
  auto pub = node->create_publisher<Image>("shm_loan_image", rclcpp::SensorDataQoS());

  ASSERT_TRUE(pub->is_native_loan_supported())
      << "CycloneDDS did not enable the iceoryx PSMX for a fixed-size type (CYCLONEDDS_URI="
      << env_value("CYCLONEDDS_URI") << ")";

  auto discovery_deadline = std::chrono::steady_clock::now() + 5s;
  while ((pub->get_subscription_count() == 0 || sub->get_publisher_count() == 0) &&
         std::chrono::steady_clock::now() < discovery_deadline) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(50ms);
  }

  auto receive_deadline = std::chrono::steady_clock::now() + 5s;
  while (received.load() == 0 && std::chrono::steady_clock::now() < receive_deadline) {
    auto loan = pub->borrow_loaned_message();
    ASSERT_TRUE(loan.is_loaned()) << "borrow_loaned_message() fell back to the heap";
    loan.get().width = 640;
    loan.get().data[0] = 0x5a;
    pub->publish(std::move(loan));
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(50ms);
  }
  EXPECT_GE(received.load(), 1);
#else
  GTEST_SKIP() << "CycloneDDS only";
#endif
}
