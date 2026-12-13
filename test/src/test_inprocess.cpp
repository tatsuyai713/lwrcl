#include "memory/message_pool.hpp"
#include <thread>
#include <gtest/gtest.h>
#include "transport/inprocess.hpp"

using namespace lwrcl::inprocess;
using lwrcl::BufferHandle;

TEST(InProcess, SharedBufferLifetime)
{
  auto context = std::make_shared<Context>();
  Node source(context), first(context), second(context);
  auto pub = source.create_publisher<BufferHandle>("camera", 1);
  std::shared_ptr<const BufferHandle> held;
  first.create_subscription<BufferHandle>("/camera", 1,
      [&](std::shared_ptr<const BufferHandle> frame, const lwrcl::MessageInfo &info) {
        EXPECT_TRUE(info.from_intra_process);
        held = frame;
      });
  second.create_subscription<BufferHandle>("camera", 1, [&](const BufferHandle &frame) {
    EXPECT_EQ(held.get(), &frame);
  });
  auto frame = std::make_unique<BufferHandle>();
  auto pixels = std::make_shared<uint8_t>(42);
  std::weak_ptr<uint8_t> lifetime = pixels;
  *frame = {pixels, 1};
  pixels.reset();
  pub->publish(std::move(frame));
  EXPECT_FALSE(held);
  EXPECT_EQ(first.spin_some(), 1u);
  ASSERT_TRUE(held);
  EXPECT_EQ(held->data(), lifetime.lock().get());
  EXPECT_EQ(second.spin_some(), 1u);
  held.reset();
  EXPECT_TRUE(lifetime.expired());
}

TEST(InProcess, HistoryIsolationAndReentrantPublish)
{
  auto context = std::make_shared<Context>();
  Node source(context), other(std::make_shared<Context>());
  auto pub = source.create_publisher<int>("a", 1);
  other.create_subscription<int>("a", 1, [](int) { FAIL(); });
  source.create_subscription<double>("a", 1, [](double) { FAIL(); });
  {
    Node sink(context);
    std::vector<int> values;
    sink.create_subscription<int>("a", lwrcl::QoS(1), [&](std::shared_ptr<int> value) {
      values.push_back(*value);
      if (*value == 2) pub->publish(3);
      *value = 9;
    });
    sink.create_subscription<int>("a", lwrcl::QoS().keep_all(),
        [&](const int &value) { values.push_back(value); });
    EXPECT_EQ(pub->get_subscription_count(), 2);
    auto value = std::make_shared<int>(2);
    pub->publish(1);
    pub->publish(value);
    while (sink.spin_some()) {}
    EXPECT_EQ(*value, 2);
    EXPECT_EQ(values, (std::vector<int>{1, 2, 2, 3, 3}));
  }
  EXPECT_EQ(pub->get_subscription_count(), 0);
  EXPECT_EQ(other.spin_some() + source.spin_some(), 0u);
  EXPECT_THROW(source.create_subscription<int>("a", 0, [](int) {}), std::invalid_argument);
}

TEST(InProcess, DroppedBufferReturnsToOwnerBeforeSpin)
{
  Node node(std::make_shared<Context>());
  auto pub = node.create_publisher<BufferHandle>("frames", 1);
  node.create_subscription<BufferHandle>("frames", 1, [](const BufferHandle &) {});
  auto pixels = std::make_shared<uint8_t>(1);
  std::weak_ptr<uint8_t> lifetime = pixels;
  BufferHandle image;
  image = {pixels, 1};
  pub->publish(image);
  pixels.reset();
  image = {};
  EXPECT_FALSE(lifetime.expired());
  pub->publish(image);
  EXPECT_TRUE(lifetime.expired());
}

TEST(InProcess, ConcurrentPublishers)
{
  Node node(std::make_shared<Context>());
  auto pub = node.create_publisher<int>("numbers", 1);
  int sum = 0;
  node.create_subscription<int>("numbers", lwrcl::QoS().keep_all(),
      [&](std::unique_ptr<int> n) { sum += *n; });
  auto send = [&] { for (int i = 0; i < 500; ++i) pub->publish(1); };
  std::thread writer(send);
  send();
  while (node.spin_some()) {}
  writer.join();
  while (node.spin_some()) {}
  EXPECT_EQ(sum, 1000);
}

TEST(InProcess, PooledSampleReturnsAfterLastReader)
{
  lwrcl::MessagePool<int> pool(1);
  Node node(std::make_shared<Context>());
  auto pub = node.create_publisher<int>("reading", 1);
  std::shared_ptr<const int> retained;
  node.create_subscription<int>("reading", 1, [&](std::shared_ptr<const int> n) { retained = n; });
  auto sample = pool.try_borrow();
  auto address = sample.get();
  *sample = 42;
  pub->publish(std::move(sample));
  EXPECT_FALSE(pool.try_borrow());
  node.spin_some();
  EXPECT_EQ(retained.get(), address);
  EXPECT_FALSE(pool.try_borrow());
  retained.reset();
  EXPECT_EQ(pool.try_borrow().get(), address);
}

TEST(InProcess, CachedReaderTracksFanoutAndReconnection)
{
  auto graph = std::make_shared<Context>();
  Node source(graph);
  auto writer = source.create_publisher<int>("cached", 2);
  std::vector<int> seen;
  auto record = [&](int value) { seen.push_back(value); };
  writer->publish(0);
  {
    Node first(graph);
    first.create_subscription<int>("cached", 2, record);
    writer->publish(1);
    EXPECT_EQ(first.spin_some(), 1u);
    Node second(graph);
    second.create_subscription<int>("cached", 2, record);
    for (int i : {2, 3, 4}) writer->publish(i);
    for (auto *node : {&first, &second})
    {
      EXPECT_EQ(node->spin_some(), 1u);
      EXPECT_EQ(node->spin_some(), 1u);
      EXPECT_EQ(node->spin_some(), 0u);
    }
  }
  writer->publish(5);
  Node replacement(graph);
  replacement.create_subscription<int>("cached", 2, record);
  writer->publish(6);
  EXPECT_EQ(replacement.spin_some(), 1u);
  EXPECT_EQ(seen, (std::vector<int>{1, 3, 4, 3, 4, 6}));
}
