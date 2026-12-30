#include <gtest/gtest.h>
#include "rclcpp/serialized_message.hpp"

using rclcpp::SerializedMessage;

TEST(SerializedBuffer, ReleaseTransfersOwnershipOfBorrowedBytes)
{
  char bytes[] = "abc";
  SerializedMessage view;
  view.set_buffer(bytes, sizeof(bytes));
  auto raw = view.release_rcl_serialized_message();
  EXPECT_EQ(view.size(), 0u);
  EXPECT_NE(raw.buffer, bytes);
  SerializedMessage adopted(std::move(raw));
  bytes[0] = 'x';
  EXPECT_STREQ(adopted.get_rcl_serialized_message().buffer, "abc");
  EXPECT_TRUE(adopted.owns_buffer());
}

TEST(SerializedBuffer, CopyPreservesCapacityAndLength)
{
  SerializedMessage original(32);
  SerializedMessage empty(original);
  EXPECT_EQ(empty.capacity(), 32u);
  EXPECT_EQ(empty.size(), 0u);
  auto &raw = original.get_rcl_serialized_message();
  raw.buffer[0] = 'a';
  raw.length = 1;
  SerializedMessage copy;
  copy = raw;
  EXPECT_EQ(copy.capacity(), 32u);
  EXPECT_NE(copy.get_rcl_serialized_message().buffer, raw.buffer);
  EXPECT_EQ(copy.get_rcl_serialized_message().buffer[0], 'a');
  original.set_buffer(raw.buffer, 1);
  EXPECT_TRUE(original.owns_buffer());
  EXPECT_EQ(original.size(), 1u);
  EXPECT_THROW(original.set_buffer(nullptr, 1), std::invalid_argument);
}

TEST(SerializedBuffer, ReleaseOwnedBufferDoesNotCopy)
{
  SerializedMessage msg(64);
  auto *buffer = msg.get_rcl_serialized_message().buffer;
  SerializedMessage adopted(msg.release_rcl_serialized_message());
  EXPECT_EQ(adopted.get_rcl_serialized_message().buffer, buffer);
  EXPECT_EQ(adopted.capacity(), 64u);
  EXPECT_EQ(msg.capacity(), 0u);
}

TEST(SerializedBuffer, InternalSliceAndInvalidLengths)
{
  SerializedMessage msg(4);
  auto &raw = msg.get_rcl_serialized_message();
  std::memcpy(raw.buffer, "abc", 4);
  EXPECT_THROW(msg.set_buffer(raw.buffer + 4, 1), std::invalid_argument);
  EXPECT_THROW(msg.set_buffer(raw.buffer + 1, 4), std::invalid_argument);
  msg.set_buffer(raw.buffer + 1, 3);
  EXPECT_TRUE(msg.owns_buffer());
  EXPECT_STREQ(raw.buffer, "bc");
  raw.length = 5;
  EXPECT_THROW(msg.reserve(8), std::invalid_argument);
  EXPECT_THROW(msg.release_rcl_serialized_message(), std::invalid_argument);
}

TEST(SerializedBuffer, MoveBorrowedSliceBackToOwner)
{
  SerializedMessage owner(4), view;
  auto *bytes = owner.get_rcl_serialized_message().buffer;
  std::memcpy(bytes, "abc", 4);
  view.set_buffer(bytes + 1, 3);
  owner = std::move(view);
  EXPECT_EQ(view.size(), 0u);
  EXPECT_TRUE(owner.owns_buffer());
  EXPECT_EQ(owner.size(), 3u);
  EXPECT_STREQ(owner.get_rcl_serialized_message().buffer, "bc");
}

TEST(SerializedBuffer, RawMoveChecksBoundsBeforeTransferringOwnership)
{
  SerializedMessage msg(4);
  auto *base = msg.get_rcl_serialized_message().buffer;
  std::memcpy(base, "abc", 4);
  rcl_serialized_message_t slice{base + 1, 4, 4};
  EXPECT_THROW(msg = slice, std::invalid_argument);
  rcl_serialized_message_t end{base + 4, 0, 0};
  EXPECT_THROW(msg = std::move(end), std::invalid_argument);
  EXPECT_THROW(msg = std::move(slice), std::invalid_argument);
  EXPECT_EQ(slice.buffer, base + 1);
  slice.length = slice.capacity = 3;
  msg = std::move(slice);
  EXPECT_EQ(slice.buffer, nullptr);
  EXPECT_EQ(msg.get_rcl_serialized_message().buffer, base);
  EXPECT_STREQ(base, "bc");
  rcl_serialized_message_t invalid{nullptr, 0, 8};
  EXPECT_THROW((void)SerializedMessage(std::move(invalid)), std::invalid_argument);
  EXPECT_THROW(msg = std::move(invalid), std::invalid_argument);
  EXPECT_EQ(msg.size(), 3u);
}

TEST(SerializedBuffer, RejectsForgedCapacityBeforeCopyMoveOrRelease)
{
  SerializedMessage source(4), destination(8);
  auto &raw = source.get_rcl_serialized_message();
  auto *base = raw.buffer;
  raw.buffer_capacity = 8;
  raw.buffer_length = 8;
  EXPECT_EQ(source.capacity(), 4u);
  EXPECT_THROW(source.checked_buffer(), std::invalid_argument);
  EXPECT_THROW(source.reserve(16), std::invalid_argument);
  EXPECT_THROW((void)SerializedMessage(source), std::invalid_argument);
  EXPECT_THROW((void)SerializedMessage(std::move(source)), std::invalid_argument);
  EXPECT_THROW(destination = source, std::invalid_argument);
  EXPECT_THROW(destination = std::move(source), std::invalid_argument);
  EXPECT_THROW(source.release_rcl_serialized_message(), std::invalid_argument);
  EXPECT_THROW(source.set_buffer(base + 2, 3), std::invalid_argument);
  EXPECT_EQ(raw.buffer, base);
  EXPECT_EQ(destination.capacity(), 8u);
  raw.buffer_length = raw.buffer_capacity = 4;
  EXPECT_EQ(source.checked_buffer().buffer, base);
}

TEST(SerializedBuffer, ForgedPointerCannotRedirectCopyOrRelease)
{
  SerializedMessage message(4), other(4);
  auto &raw = message.get_rcl_serialized_message();
  auto *base = raw.buffer;
  char external[] = "abc";
  raw.buffer = external;
  raw.length = 4;
  other.get_rcl_serialized_message().buffer_length = 4;
  EXPECT_THROW(message = other, std::invalid_argument);
  EXPECT_THROW(message.reserve(4), std::invalid_argument);
  EXPECT_THROW(message.release_rcl_serialized_message(), std::invalid_argument);
  EXPECT_STREQ(external, "abc");
  raw.buffer = base;
  EXPECT_EQ(message.checked_buffer().buffer, base);
  message.set_buffer(external, 4);
  raw.capacity = 8;
  EXPECT_THROW(message.reserve(8), std::invalid_argument);
  raw.capacity = 4;
  raw.buffer = external + 1;
  EXPECT_THROW(message.checked_buffer(), std::invalid_argument);
}

TEST(SerializedBuffer, MoveAndReuseMaintainStorageBounds)
{
  SerializedMessage source(4);
  auto &raw = source.get_rcl_serialized_message();
  std::memcpy(raw.buffer, "abc", 4);
  raw.length = 4;
  auto *base = raw.buffer;
  SerializedMessage moved(std::move(source));
  EXPECT_EQ(moved.checked_buffer().buffer, base);
  EXPECT_EQ(source.checked_buffer().buffer, nullptr);
  source.reserve(9);
  source = std::move(moved);
  EXPECT_EQ(moved.checked_buffer().buffer, nullptr);
  EXPECT_EQ(source.checked_buffer().buffer, base);
  EXPECT_EQ(source.capacity(), 4u);
  source.reserve(16);
  EXPECT_EQ(source.capacity(), 16u);
  EXPECT_STREQ(source.checked_buffer().buffer, "abc");
  char bytes[] = "xyz";
  moved.set_buffer(bytes, 4);
  source = std::move(moved);
  EXPECT_FALSE(source.owns_buffer());
  EXPECT_EQ(source.checked_buffer().buffer, bytes);
  EXPECT_EQ(moved.checked_buffer().buffer, nullptr);
  source.reserve(1);
  EXPECT_TRUE(source.owns_buffer());
  EXPECT_NE(source.checked_buffer().buffer, bytes);
  EXPECT_STREQ(source.checked_buffer().buffer, "xyz");
}

TEST(SerializedBuffer, InvalidBorrowedSliceLeavesBothObjectsIntact)
{
  SerializedMessage owner(4), view;
  auto *base = owner.checked_buffer().buffer;
  std::memcpy(base, "abc", 4);
  view.set_buffer(base + 2, 3);
  EXPECT_THROW(owner = std::move(view), std::invalid_argument);
  EXPECT_EQ(view.checked_buffer().buffer, base + 2);
  EXPECT_EQ(owner.checked_buffer().buffer, base);
  EXPECT_STREQ(base, "abc");
  rcl_serialized_message_t raw{base + 1, 2, 4};
  EXPECT_THROW(owner = std::move(raw), std::invalid_argument);
  EXPECT_EQ(raw.buffer, base + 1);
}

TEST(SerializedBuffer, BorrowedMovePreservesSpareCapacity)
{
  char bytes[8] = "abc";
  SerializedMessage source;
  source.set_buffer(bytes, sizeof(bytes));
  source.get_rcl_serialized_message().length = 3;
  SerializedMessage moved(std::move(source));
  EXPECT_EQ(moved.checked_buffer().buffer, bytes);
  EXPECT_EQ(moved.size(), 3u);
  EXPECT_EQ(moved.capacity(), sizeof(bytes));
  EXPECT_EQ(source.capacity(), 0u);
  SerializedMessage target(32);
  target = std::move(moved);
  EXPECT_FALSE(target.owns_buffer());
  EXPECT_EQ(target.checked_buffer().buffer, bytes);
  EXPECT_EQ(target.size(), 3u);
  EXPECT_EQ(target.capacity(), sizeof(bytes));
  target.get_rcl_serialized_message().length = sizeof(bytes);
  EXPECT_EQ(target.size(), sizeof(bytes));
  EXPECT_EQ(moved.capacity(), 0u);
}
