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
