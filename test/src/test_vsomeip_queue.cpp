#include <gtest/gtest.h>
#include "subscription.hpp"
#include <future>

namespace lwrcl
{
  // Exercise the real receive queue and wait set without a routing daemon.
  struct WaitSample { int value; };
  template<>
  class Subscription<WaitSample> : public SubscriberWaitSet<WaitSample>
  {
  public:
    Subscription() : SubscriberWaitSet<WaitSample>({}, nullptr, 1) {}
  };
}

namespace
{
using Sample = std::vector<uint8_t>;
using Queue = lwrcl::SubscriberWaitSet<Sample>;

TEST(VsomeipQueue, ArrivalWakesMultipleSetsAndAllowsUnregistration)
{
  using namespace std::chrono_literals;
  auto sub = std::make_shared<lwrcl::Subscription<lwrcl::WaitSample>>();
  lwrcl::WaitSet a, b;
  a.add_subscription(sub);
  b.add_subscription(sub);
  auto waiter = std::async(std::launch::async, [&] { return a.wait(1s).kind(); });
  auto second = std::async(std::launch::async, [&] { return b.wait(1s).kind(); });
  sub->on_message_received(std::make_shared<lwrcl::WaitSample>());
  EXPECT_EQ(waiter.get(), lwrcl::WaitResultKind::Ready);
  EXPECT_EQ(second.get(), lwrcl::WaitResultKind::Ready);
  a.remove_subscription(sub);
  EXPECT_EQ(a.wait(0ns).kind(), lwrcl::WaitResultKind::Empty);
  lwrcl::WaitSample sample;
  lwrcl::MessageInfo info;
  ASSERT_TRUE(sub->take(sample, info));
  EXPECT_EQ(b.wait(0ns).kind(), lwrcl::WaitResultKind::Timeout);
  sub->on_message_received(std::make_shared<lwrcl::WaitSample>());
  EXPECT_EQ(b.wait(0ns).kind(), lwrcl::WaitResultKind::Ready);
}

TEST(VsomeipQueue, EmptyWaitSetAcceptsExtremeTimeouts)
{
  lwrcl::WaitSet waitset;
  EXPECT_EQ(waitset.wait_for(std::chrono::milliseconds::max()).kind(), lwrcl::WaitResultKind::Empty);
  EXPECT_EQ(waitset.wait(std::chrono::hours::max()).kind(), lwrcl::WaitResultKind::Empty);
}

TEST(VsomeipQueue, PollOnlyTransfersOwnedStorage)
{
  Queue queue({}, nullptr, 1);
  auto sample = std::make_shared<Sample>(1024 * 1024, 42);
  auto data = sample->data();
  queue.on_message_received(std::move(sample));
  ASSERT_EQ(queue.buffered_count(), 1u);
  Sample result;
  lwrcl::MessageInfo info;
  ASSERT_TRUE(queue.take(result, info));
  EXPECT_EQ(result.data(), data);
  EXPECT_FALSE(queue.has_message());
  EXPECT_FALSE(queue.take(result, info));
}

TEST(VsomeipQueue, RetainedSamplesAreNotMovedFrom)
{
  std::shared_ptr<Sample> held;
  Queue queue([&](auto msg) { held = std::move(msg); }, nullptr, 2);
  queue.on_message_received(std::make_shared<Sample>(16, 42));
  Sample result;
  lwrcl::MessageInfo info;
  ASSERT_TRUE(queue.take(result, info));
  ASSERT_TRUE(held);
  EXPECT_EQ(*held, Sample(16, 42));
  EXPECT_EQ(result, *held);
  EXPECT_NE(result.data(), held->data());
}

TEST(VsomeipQueue, EvictionAndTakeReleaseSamplesOutsideQueueLock)
{
  Queue queue({}, nullptr, 1);
  int released = 0;
  auto sample = [&] {
    return std::shared_ptr<Sample>(new Sample, [&](Sample *p) {
      ++released;
      queue.on_message_received(std::make_shared<Sample>(1, 77));
      delete p;
    });
  };
  queue.on_message_received(sample());
  queue.on_message_received(std::make_shared<Sample>(1, 42));
  EXPECT_EQ(released, 1);
  auto out = sample();
  lwrcl::MessageInfo info;
  ASSERT_TRUE(queue.take(out, info));
  EXPECT_EQ(released, 2);
  EXPECT_EQ(*out, Sample(1, 77));
  EXPECT_EQ(queue.buffered_count(), 1u);
}
} // namespace
