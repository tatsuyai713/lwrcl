#include "memory/message_pool.hpp"
#include <thread>
#include <gtest/gtest.h>
#include "transport/inprocess.hpp"

using namespace lwrcl::inprocess;
using lwrcl::BufferHandle;

TEST(InProcess, SpinOneRotatesReadersAndPreservesPendingWork)
{
  Node node(std::make_shared<Context>());
  auto pub = node.create_publisher<int>("shared", 3);
  std::vector<int> a, b;
  node.create_subscription<int>("shared", 3, [&](int value) { a.push_back(value); });
  node.create_subscription<int>("shared", 3, [&](int value) { b.push_back(value); });
  pub->publish(1);
  pub->publish(2);
  pub->publish(3);
  for (size_t i = 1; i <= 4; ++i)
  {
    ASSERT_TRUE(node.spin_one());
    EXPECT_EQ(a.size() + b.size(), i);
    if (i % 2 == 0) EXPECT_EQ(a, b);
  }
  EXPECT_EQ(node.spin_some(), 2u);
  EXPECT_EQ(a, (std::vector<int>{1, 2, 3}));
  EXPECT_EQ(a, b);
  pub->publish(4);
  ASSERT_TRUE(node.spin_one());
#ifdef __linux__
  EXPECT_EQ(node.wait_set().wait(std::chrono::milliseconds(0)).kind(), lwrcl::WaitResultKind::Ready);
#endif
  ASSERT_TRUE(node.spin_one());
#ifdef __linux__
  EXPECT_EQ(node.wait_set().wait(std::chrono::milliseconds(0)).kind(), lwrcl::WaitResultKind::Timeout);
#endif
  EXPECT_FALSE(node.spin_one());
  EXPECT_EQ(a, b);
}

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

// transient_local: a late subscription gets the kept samples once, oldest first, with their
// original sequence numbers (at most its own depth); the replay does not advance the publisher's
// sequence.
TEST(InProcess, TransientLocalReplayKeepsOrderAndSequence)
{
  auto context = std::make_shared<Context>();
  Node node(context);
  auto pub = node.create_publisher<int>("latched", lwrcl::QoS(3).transient_local());
  for (int i = 1; i <= 5; ++i) pub->publish(i);
  std::vector<std::pair<int, uint64_t>> got;
  node.create_subscription<int>("latched", lwrcl::QoS(10).transient_local(),
      [&](const int &n, const lwrcl::MessageInfo &info) { got.emplace_back(n, info.sequence_number); });
  while (node.spin_some()) {}
  EXPECT_EQ(got, (std::vector<std::pair<int, uint64_t>>{{3, 3}, {4, 4}, {5, 5}}));
  pub->publish(6);
  while (node.spin_some()) {}
  ASSERT_EQ(got.size(), 4u);
  EXPECT_EQ(got.back(), (std::pair<int, uint64_t>{6, 6}));

  std::vector<int> last;
  node.create_subscription<int>("latched", lwrcl::QoS(1).transient_local(),
      [&](const int &n) { last.push_back(n); });
  while (node.spin_some()) {}
  EXPECT_EQ(last, std::vector<int>{6});
}

// A transient_local subscription created while the publisher is publishing sees every sample
// once and in order: from the replay or live, never both.
TEST(InProcess, TransientLocalLateJoinerWhilePublishing)
{
  auto context = std::make_shared<Context>();
  Node writer_node(context), reader_node(context);
  auto pub = writer_node.create_publisher<int>("stream", lwrcl::QoS(1000).transient_local());
  std::atomic<bool> stop{false};
  std::thread writer([&] {
    for (int i = 1; !stop.load(); ++i) pub->publish(i);
  });
  std::vector<std::vector<int>> received(20);
  for (auto &values : received)
  {
    reader_node.create_subscription<int>("stream", lwrcl::QoS().keep_all().transient_local(),
        [&values](const int &n) { values.push_back(n); });
    std::this_thread::sleep_for(std::chrono::microseconds(200));
  }
  stop = true;
  writer.join();
  while (reader_node.spin_some()) {}
  for (const auto &values : received)
  {
    ASSERT_FALSE(values.empty());
    for (size_t i = 1; i < values.size(); ++i)
    {
      ASSERT_EQ(values[i], values[i - 1] + 1) << "duplicate, gap or reordering at " << i;
    }
  }
}

TEST(InProcess, SystemDefaultHistoryUsesTransportDepth)
{
  auto context = std::make_shared<Context>();
  Node node(context);
  lwrcl::SystemDefaultsQoS qos;
  qos.best_effort();
  auto pub = node.create_publisher<int>("defaults", qos);
  int first = -1;
  node.create_subscription<int>("defaults", qos, [&](const int &value) {
    if (first < 0) first = value;
  });
  for (int i = 0; i < 12; ++i) pub->publish(i);
  for (int i = 0; i < 10; ++i) EXPECT_EQ(node.spin_some(), 1u);
  EXPECT_EQ(node.spin_some(), 0u);
  EXPECT_EQ(first, 2);
}

TEST(InProcess, DepthIsNotTruncatedTo16Bits)
{
  auto context = std::make_shared<Context>();
  Node node(context);
  const size_t depth = 65537;
  auto pub = node.create_publisher<int>("wide", depth);
  auto sub = node.create_subscription<int>("wide", depth, [](int) {});
  ASSERT_EQ(sub->history_limit(), depth);
  pub->publish(1);
  pub->publish(2);
  int value = 0;
  ASSERT_TRUE(sub->take(value));
  EXPECT_EQ(value, 1);
  ASSERT_TRUE(sub->take(value));
  EXPECT_EQ(value, 2);
  EXPECT_FALSE(sub->take(value));
}

TEST(InProcess, TransientEvictionAllowsReentrantDeleter)
{
  Node node(std::make_shared<Context>());
  auto pub = node.create_publisher<int>("reenter", lwrcl::QoS(1).transient_local());
  auto sub = node.create_subscription<int>("reenter", 1, [](int) {});
  pub->publish(std::shared_ptr<const int>(new int(1), [weak = std::weak_ptr(pub)](const int *p) {
    delete p;
    if (auto writer = weak.lock()) writer->publish(3);
  }));
  pub->publish(2);
  int value;
  ASSERT_TRUE(sub->take(value));
  EXPECT_EQ(value, 3);
}

TEST(InProcess, VolatileEvictionReentersTransient)
{
  Node node(std::make_shared<Context>());
  auto writer = node.create_publisher<int>("test", lwrcl::QoS(1).transient_local());
  auto other = node.create_publisher<int>("test", 1);
  auto a = node.create_subscription<int>("test", 1, [](int) {});
  auto b = node.create_subscription<int>("test", 1, [](int) {});
  other->publish(std::shared_ptr<const int>(new int(1), [writer](const int *p){
    delete p;
    writer->publish(3);
  }));
  writer->publish(2);
  auto late = node.create_subscription<int>("test", lwrcl::QoS(1).transient_local(), [](int) {});
  int value;
  for (auto &reader : {a, b, late}) {
    ASSERT_TRUE(reader->take(value));
    EXPECT_EQ(value, 3);
    EXPECT_FALSE(reader->take(value));
  }
}

TEST(InProcess, DispatchSnapshotTracksChangesDuringCallbacks)
{
  Node node(std::make_shared<Context>());
  auto writer = node.create_publisher<int>("commands", 2);
  auto late_writer = node.create_publisher<int>("later", 2);
  std::vector<int> calls;
  auto removed = node.create_subscription<int>("commands", 2, [&](int) { calls.push_back(2); });
  std::weak_ptr<Pending> lifetime = removed;
  node.create_subscription<int>("commands", 2, [&](int) {
    calls.push_back(1);
    node.remove_rpc_entities(removed);
    removed.reset();
    EXPECT_FALSE(lifetime.expired());
    node.create_subscription<int>("later", 2, [&](int value) { calls.push_back(value); });
    late_writer->publish(3);
  });
  writer->publish(0);
  EXPECT_EQ(node.spin_some(), 2u);
  EXPECT_EQ(calls, (std::vector<int>{1, 2}));
  EXPECT_TRUE(lifetime.expired());
  EXPECT_TRUE(node.spin_one());
  EXPECT_EQ(calls, (std::vector<int>{1, 2, 3}));
  EXPECT_EQ(writer->get_subscription_count(), 1);
}

TEST(InProcess, FanoutPreservesOrderAcrossReaderExpiryAndReconnection)
{
  Node node(std::make_shared<Context>());
  auto writer = node.create_publisher<int>("fanout", 2);
  std::vector<Pending::SharedPtr> readers;
  std::vector<int> calls;
  for (int i = 0; i < 12; ++i)
    readers.push_back(node.create_subscription<int>("fanout", 2, [&, i](int n) { calls.push_back(n + i); }));
  writer->publish(0);
  writer->publish(20);
  EXPECT_EQ(node.spin_some(), 12u);
  EXPECT_EQ(node.spin_some(), 12u);
  std::vector<int> expected;
  for (int base : {0, 20})
    for (int i = 11; i >= 0; --i) expected.push_back(base + i);
  EXPECT_EQ(calls, expected);

  for (int i : {0, 1, 4, 6, 9})
  {
    std::weak_ptr<Pending> lifetime = readers[i];
    node.remove_rpc_entities(readers[i]);
    readers[i].reset();
    EXPECT_TRUE(lifetime.expired());
  }
  calls.clear();
  writer->publish(0);
  EXPECT_EQ(writer->get_subscription_count(), 7);
  EXPECT_EQ(node.spin_some(), 7u);
  EXPECT_EQ(calls, (std::vector<int>{11, 10, 8, 7, 5, 3, 2}));
  node.create_subscription<int>("fanout", 2, [&](int n) { calls.push_back(n + 12); });
  calls.clear();
  writer->publish(0);
  EXPECT_EQ(node.spin_some(), 8u);
  EXPECT_EQ(calls, (std::vector<int>{12, 11, 10, 8, 7, 5, 3, 2}));
}

TEST(InProcess, VolatileEvictionFinishesFanoutBeforeReentrantPublish)
{
  Node node(std::make_shared<Context>());
  auto writer = node.create_publisher<int>("volatile", 1);
  auto a = node.create_subscription<int>("volatile", 1, [](int) {});
  auto b = node.create_subscription<int>("volatile", 1, [](int) {});
  writer->publish(std::shared_ptr<const int>(new int(1), [writer](const int *sample) {
    delete sample;
    writer->publish(3);
  }));
  int value = 0;
  ASSERT_TRUE(b->take(value));
  EXPECT_EQ(value, 1);
  writer->publish(2);
  ASSERT_TRUE(a->take(value));
  EXPECT_EQ(value, 3);
  ASSERT_TRUE(b->take(value));
  EXPECT_EQ(value, 3);
}

TEST(InProcess, SpinOneCallbackMayReleaseLastNodeOwner)
{
  for (bool throws : {false, true})
  {
    auto node = std::make_shared<Node>(std::make_shared<Context>());
    auto writer = node->create_publisher<int>("shutdown", 1);
    node->create_subscription<int>("shutdown", 1, [](int) {});
    node->create_subscription<int>("shutdown", 1, [&](int) {
      node.reset();
      if (throws) throw std::runtime_error("callback");
    });
    writer->publish(1);
    if (throws)
    {
      EXPECT_THROW(node->spin_one(), std::runtime_error);
    }
    else
    {
      EXPECT_TRUE(node->spin_one());
    }
    EXPECT_FALSE(node);
  }
}
