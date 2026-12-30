/**
 * @file test_serialization.cpp
 * @brief Test: SerializedMessage and Serialization<T> encode/decode
 *
 * Covers: SerializedMessage construction, copy, move, reserve, size,
 *         Serialization::serialize_message, deserialize_message
 */
#include <gtest/gtest.h>
#include <cstring>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

class SerializationTest : public ::testing::Test {
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

TEST_F(SerializationTest, DefaultConstruct) {
  lwrcl::SerializedMessage sm;
  EXPECT_EQ(sm.size(), 0u);
}

TEST_F(SerializationTest, ReserveAndCapacity) {
  lwrcl::SerializedMessage sm;
  sm.reserve(256);
  EXPECT_GE(sm.capacity(), 256u);
}

TEST_F(SerializationTest, CopyConstruct) {
  lwrcl::SerializedMessage sm(64);
  std::memset(sm.get_rcl_serialized_message().buffer, 0xAB, 64);
  sm.get_rcl_serialized_message().length = 64;

  lwrcl::SerializedMessage sm2(sm);
  ASSERT_EQ(sm2.size(), 64u);
  ASSERT_NE(sm2.get_rcl_serialized_message().buffer, nullptr);
  EXPECT_EQ(std::memcmp(
      sm.get_rcl_serialized_message().buffer,
      sm2.get_rcl_serialized_message().buffer, sm.size()), 0);
}

TEST_F(SerializationTest, MoveConstruct) {
  lwrcl::SerializedMessage sm(128);
  std::memset(sm.get_rcl_serialized_message().buffer, 0xCD, 128);
  sm.get_rcl_serialized_message().length = 128;
  size_t orig_size = sm.size();
  lwrcl::SerializedMessage sm2(std::move(sm));
  EXPECT_EQ(sm2.size(), orig_size);
  ASSERT_NE(sm2.get_rcl_serialized_message().buffer, nullptr);
  EXPECT_EQ(static_cast<unsigned char>(sm2.get_rcl_serialized_message().buffer[0]), 0xCDu);
  EXPECT_EQ(sm.size(), 0u); // moved-from
}

TEST_F(SerializationTest, SerializeDeserializeString) {
  std_msgs::msg::String original;
  original.data = "serialize_me";

  lwrcl::SerializedMessage serialized;
  lwrcl::Serialization<std_msgs::msg::String>::serialize_message(&original, &serialized);
  EXPECT_GT(serialized.size(), 0u);

  std_msgs::msg::String deserialized;
  lwrcl::Serialization<std_msgs::msg::String>::deserialize_message(&serialized, &deserialized);
  EXPECT_EQ(deserialized.data, "serialize_me");
}

TEST_F(SerializationTest, RejectsInvalidLengthBeforeDecoding) {
  lwrcl::SerializedMessage serialized(8);
  serialized.get_rcl_serialized_message().length = 9;
  std_msgs::msg::String out;
  EXPECT_THROW(lwrcl::Serialization<std_msgs::msg::String>::deserialize_message(&serialized, &out),
               std::invalid_argument);
}

#if defined(LWRCL_NATIVE_RUNTIME) || defined(LWRCL_BACKEND_CYCLONEDDS) || defined(LWRCL_BACKEND_ZENOH) || \
    defined(LWRCL_BACKEND_VSOMEIP) || defined(LWRCL_BACKEND_ADAPTIVE_AUTOSAR)
TEST_F(SerializationTest, RejectsMissingPayloadAndUnsupportedEncapsulation) {
  using Codec = lwrcl::Serialization<std_msgs::msg::String>;
  std_msgs::msg::String msg;
  msg.data = "unchanged";
  lwrcl::SerializedMessage serialized;
  Codec::serialize_message(&msg, &serialized);
  auto &raw = serialized.get_rcl_serialized_message();
  const auto length = raw.length;
  raw.length = 4;
  EXPECT_THROW(Codec::deserialize_message(&serialized, &msg), std::runtime_error);
  EXPECT_EQ(msg.data, "unchanged");
  raw.length = length;
  raw.buffer[0] = 1;
  EXPECT_THROW(Codec::deserialize_message(&serialized, &msg), std::runtime_error);
  EXPECT_EQ(msg.data, "unchanged");
}
#endif

TEST_F(SerializationTest, RejectsModifiedStorageBeforeEncoding) {
  using Codec = lwrcl::Serialization<std_msgs::msg::String>;
  std_msgs::msg::String msg;
  msg.data = "hello";
  lwrcl::SerializedMessage serialized(128);
  auto &raw = serialized.get_rcl_serialized_message();
  auto *base = raw.buffer;
  char external[128] = "unchanged";
  raw.buffer = external;
  EXPECT_THROW(Codec::serialize_message(&msg, &serialized), std::invalid_argument);
  EXPECT_STREQ(external, "unchanged");
  raw.buffer = base;
  raw.capacity = 256;
  EXPECT_THROW(Codec::serialize_message(&msg, &serialized), std::invalid_argument);
  raw.capacity = 128;
  EXPECT_NO_THROW(Codec::serialize_message(&msg, &serialized));
  EXPECT_GT(serialized.size(), 0u);
}
