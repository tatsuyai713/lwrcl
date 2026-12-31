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
#include "sensor_msgs/msg/image.hpp"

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

TEST(ZenohPayload, DecodesUnalignedAndFragmentedCdr) {
  using Message = std_msgs::msg::String;
  for (const size_t length : {17u, 128u, 307200u}) {
    Message msg;
    msg.data.assign(length, 'x');
    msg.data.back() = 'z';
    lwrcl::SerializedMessage sm;
    lwrcl::Serialization<Message>::serialize_message(&msg, &sm);
    const auto &raw = sm.get_rcl_serialized_message();
    std::vector<uint8_t> data(raw.length + 1);
    std::memcpy(data.data() + 1, raw.buffer, raw.length);
    zenoh::Bytes unaligned(data.data() + 1, raw.length, [](uint8_t *) {});
    auto decoded = lwrcl::zenoh_compat::decode_payload<Message>(unaligned);
    ASSERT_TRUE(decoded);
    EXPECT_EQ(decoded->data, msg.data);

    zenoh::Bytes::Writer writer;
    writer.append(zenoh::Bytes(std::vector<uint8_t>(raw.buffer, raw.buffer + 3)));
    writer.append(zenoh::Bytes(std::vector<uint8_t>(raw.buffer + 3, raw.buffer + raw.length)));
    decoded = lwrcl::zenoh_compat::decode_payload<Message>(std::move(writer).finish());
    ASSERT_TRUE(decoded);
    EXPECT_EQ(decoded->data, msg.data);
  }
  EXPECT_FALSE(lwrcl::zenoh_compat::decode_payload<Message>(zenoh::Bytes("abc")));
}

TEST(ZenohPayload, HeapCdrMatchesGeneratedBytesAndOutlivesPublisherStorage) {
  using Image = sensor_msgs::msg::Image;
  auto message = std::make_unique<Image>();
  message->header.frame_id = "cam";
  message->width = message->step = 640;
  message->height = 480;
  message->encoding = "mono8";
  message->data.assign(640 * 480, 0x5a);
  const auto expected = lwrcl::Serialization<Image>::serialize_to_vector(*message);
  auto payload = lwrcl::zenoh_compat::encode_heap_payload(*message, expected.size());
  auto clone = payload.clone();
  message.reset();
  payload = zenoh::Bytes();
  EXPECT_EQ(clone.as_vector(), expected);
}

TEST(ZenohPayload, HeapCdrHandlesSerializationFailure) {
  std_msgs::msg::String message;
  message.data = "sample";
  EXPECT_THROW(lwrcl::zenoh_compat::encode_heap_payload(message, 3), std::invalid_argument);
  EXPECT_EQ(lwrcl::zenoh_compat::encode_heap_payload(message, 0).size(), 0u);
}

#if defined(Z_FEATURE_SHARED_MEMORY) && defined(Z_FEATURE_UNSTABLE_API)
TEST(ZenohTransport, RechecksMixedAndDisconnectedPeersWithoutPollingEverySend) {
  struct Peer {
    bool shared;
    bool is_shm() const { return shared; }
  };
  struct Session {
    mutable int probes = 0;
    std::vector<Peer> peers = {{false}, {false}};
    bool fail = false;
    std::vector<Peer> get_transports(zenoh::ZResult *status) const {
      ++probes;
      if (fail) throw std::runtime_error("transport query failed");
      *status = Z_OK;
      return peers;
    }
  } session;
  lwrcl::zenoh_shm::TransportSupport<Session> hint;
  const auto start = std::chrono::steady_clock::now();
  EXPECT_FALSE(hint.may_use_shm(session, start));
  session.peers.push_back({true});
  EXPECT_FALSE(hint.may_use_shm(session, start + 100ms));
  EXPECT_EQ(session.probes, 1);
  EXPECT_TRUE(hint.may_use_shm(session, start + 250ms));
  EXPECT_EQ(session.probes, 2);
  session.peers.clear();
  EXPECT_TRUE(hint.may_use_shm(session, start + 500ms));
  session.peers.push_back({false});
  EXPECT_FALSE(hint.may_use_shm(session, start + 750ms));
  session.fail = true;
  EXPECT_TRUE(hint.may_use_shm(session, start + 1s));

  struct LegacySession {};
  lwrcl::zenoh_shm::TransportSupport<LegacySession> legacy;
  EXPECT_TRUE(legacy.may_use_shm(LegacySession{}));
}
#endif

namespace {
struct SparseSample {
  uint8_t value;
  bool fill;
};
}

namespace lwrcl {
template<>
class Serialization<SparseSample> {
public:
  static void serialize_into(const SparseSample &sample, char *out, size_t size) {
    if (sample.fill) std::memset(out, sample.value, size);
    else out[0] = static_cast<char>(sample.value);  // Leave padding untouched.
  }
};
}

TEST(ZenohHeapCache, ReusesOnlyAfterFinalCloneAndClearsPadding) {
  using namespace lwrcl::zenoh_compat;
  constexpr size_t size = 64 * 1024;
  auto cache = std::make_shared<HeapCache>();
  auto bytes = encode_heap_payload(SparseSample{5, true}, size, cache);
  auto clone = bytes.clone();
  const auto *first = bytes.slice_iter().next()->data;
  bytes = zenoh::Bytes();
  EXPECT_FALSE(cache->take(size));
  auto simultaneous = encode_heap_payload(SparseSample{6, true}, size, cache);
  EXPECT_NE(simultaneous.slice_iter().next()->data, first);
  EXPECT_EQ(clone.as_vector().back(), 5);
  clone = zenoh::Bytes();
  EXPECT_FALSE(cache->take(size + 1));
  auto reused = encode_heap_payload(SparseSample{7, false}, size, cache);
  EXPECT_EQ(reused.slice_iter().next()->data, first);
  std::vector<uint8_t> expected(size);
  expected.front() = 7;
  EXPECT_EQ(reused.as_vector(), expected);
  std::weak_ptr<HeapCache> weak = cache;
  cache.reset();
  EXPECT_TRUE(weak.expired());
  EXPECT_EQ(reused.as_vector(), expected);
  EXPECT_EQ(simultaneous.as_vector().back(), 6);
}

TEST(ZenohHeapCache, ConcurrentReturnsAndCapacityBound) {
  using namespace lwrcl::zenoh_compat;
  EXPECT_FALSE(HeapCache::eligible(64 * 1024 - 1));
  EXPECT_TRUE(HeapCache::eligible(1024 * 1024));
  EXPECT_FALSE(HeapCache::eligible(1024 * 1024 + 1));
  auto cache = std::make_shared<HeapCache>();
  std::vector<std::thread> senders;
  for (uint8_t id = 1; id <= 4; ++id) {
    senders.emplace_back([cache, id] {
      for (size_t i = 0; i < 16; ++i) {
        const size_t size = 64 * 1024 + (i % 2);
        auto payload = encode_heap_payload(SparseSample{id, true}, size, cache);
        auto clone = payload.clone();
        payload = zenoh::Bytes();
        EXPECT_EQ(clone.as_vector(), std::vector<uint8_t>(size, id));
      }
    });
  }
  for (auto &sender : senders) sender.join();
}
