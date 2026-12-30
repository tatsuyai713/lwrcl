#include <gtest/gtest.h>
#include "core/wait_set.hpp"
#include "core/polling_wait_set.hpp"

namespace
{
using namespace lwrcl;
using namespace std::chrono_literals;

TEST(WaitSetCore, StrongSubscriptionPolling)
{
  struct Holder
  {
    bool ready;
    bool has_message() const { return ready; }
  };
  std::vector<Holder> entries;
  auto running = [] { return true; };
  EXPECT_EQ(core::poll_subscriptions(entries, -1ns, running).kind(), WaitResultKind::Empty);
  entries.push_back({false});
  EXPECT_EQ(core::poll_subscriptions(entries, 0ns, running).kind(), WaitResultKind::Timeout);
  EXPECT_EQ(core::poll_subscriptions(entries, 100us, running).kind(), WaitResultKind::Timeout);
  EXPECT_EQ(core::poll_subscriptions(entries, -1ns, [] { return false; }).kind(), WaitResultKind::Error);
  entries.push_back({true});
  EXPECT_EQ(core::poll_subscriptions(entries, 0ns, running).kind(), WaitResultKind::Ready);
}

TEST(WaitSetCore, ExclusiveRegistrationAndReuse)
{
  auto guard = std::make_shared<GuardCondition>();
  auto timer = std::make_shared<TimerBase>(Duration(1s), [] {}, nullptr, Clock::ClockType::STEADY_TIME);
  auto waitable = std::make_shared<Waitable>();
  ThreadSafeWaitSet second;
  {
    DynamicWaitSet first({}, {guard}, {timer});
    first.add_waitable(waitable);
    EXPECT_THROW(second.add_guard_condition(guard), std::runtime_error);
    EXPECT_THROW(second.add_timer(timer), std::runtime_error);
    EXPECT_THROW(second.add_waitable(waitable), std::runtime_error);
    first.remove_timer(timer);
    second.add_timer(timer);
    second.remove_timer(timer);
  }
  second.add_guard_condition(guard);
  second.add_waitable(waitable);
  guard->trigger();
  EXPECT_EQ(second.wait(std::chrono::seconds::max()).kind(), WaitResultKind::Ready);
  EXPECT_EQ(second.wait(0ns).kind(), WaitResultKind::Timeout);
  second.remove_guard_condition(guard);
  second.remove_waitable(waitable);
  EXPECT_EQ(second.wait().kind(), WaitResultKind::Empty);
}

TEST(WaitSetCore, ConstructorRollbackAndPrune)
{
  auto a = std::make_shared<GuardCondition>();
  auto b = std::make_shared<GuardCondition>();
  EXPECT_THROW((void)DynamicWaitSet({}, {a, b, a}), std::runtime_error);
  DynamicWaitSet ws({}, {a, b});
  a.reset();
  ws.prune_deleted_entities();
  EXPECT_EQ(ws.size_of_guard_conditions(), 1u);
  b->trigger();
  EXPECT_EQ(ws.wait(0ns).kind(), WaitResultKind::Ready);
  EXPECT_EQ(ws.wait(0ns).kind(), WaitResultKind::Timeout);
}

TEST(WaitSetCore, ExpiredAndSelfRemovingEntities)
{
  ThreadSafeWaitSet ws;
  auto guard = std::make_shared<GuardCondition>();
  ws.add_guard_condition(guard);
  guard.reset();
  EXPECT_EQ(ws.wait(0ns).kind(), WaitResultKind::Empty);
  struct SelfRemoving : Waitable, std::enable_shared_from_this<SelfRemoving>
  {
    ThreadSafeWaitSet &owner;
    explicit SelfRemoving(ThreadSafeWaitSet &ws) : owner(ws) {}
    bool is_ready() override
    {
      owner.remove_waitable(shared_from_this());
      return false;
    }
  };
  auto first = std::make_shared<SelfRemoving>(ws);
  auto second = std::make_shared<SelfRemoving>(ws);
  ws.add_waitable(first);
  ws.add_waitable(second);
  ws.wait(0ns);
  EXPECT_EQ(ws.size_of_waitables(), 0u);
  ws.add_waitable(first);
  ws.wait(0ns);
  EXPECT_EQ(ws.size_of_waitables(), 0u);
}

template<class T>
struct Sub
{
  std::function<bool()> probe = [] { return true; };
  bool has_message() { return probe(); }
  bool take(T &, MessageInfo &) { return true; }
};
struct Holder
{
  void *id;
  std::function<bool()> has_message;
  std::function<bool(void *, MessageInfo &)> take;
};
TEST(WaitSetCore, PollingEmptyAndLargeTimeout)
{
  core::PollingWaitSet<Sub, Holder, lwrcl::ok> ws;
  EXPECT_EQ(ws.wait(0ns).kind(), WaitResultKind::Empty);
  auto sub = std::make_shared<Sub<int>>();
  ws.add_subscription(sub);
  EXPECT_EQ(ws.wait(std::chrono::seconds::max()).kind(), WaitResultKind::Ready);
  EXPECT_EQ(ws.wait_for(std::chrono::milliseconds::max()).kind(), WaitResultKind::Ready);
}

class Polling : public core::PollingWaitSet<Sub, Holder, lwrcl::ok>
{
public:
  using PollingWaitSet::PollingWaitSet;
};

TEST(WaitSetCore, PollingMixedConstructorAndRegistrationErrors)
{
  auto a = std::make_shared<Sub<int>>();
  auto b = std::make_shared<Sub<double>>();
  Polling ws({{a}, {b}});
  EXPECT_EQ(ws.size_of_subscriptions(), 2u);
  EXPECT_EQ(ws.wait(0ns).kind(), WaitResultKind::Ready);
  EXPECT_THROW(ws.add_subscription(a), std::runtime_error);
  EXPECT_THROW((void)Polling({{a}, {a}}), std::runtime_error);
  std::shared_ptr<Sub<int>> absent;
  EXPECT_THROW(ws.add_subscription(absent), std::invalid_argument);
  EXPECT_THROW(ws.remove_subscription(absent), std::invalid_argument);
  ws.remove_subscription(a);
  EXPECT_THROW(ws.remove_subscription(a), std::runtime_error);
  ws.remove_subscription(b);
  EXPECT_EQ(ws.wait().kind(), WaitResultKind::Empty);
  ws.add_subscription(b);
  EXPECT_EQ(ws.wait_for(0ns).kind(), WaitResultKind::Ready);
}

TEST(WaitSetCore, PollingExpiredSubscriptionsAndDetachedHolders)
{
  auto sub = std::make_shared<Sub<int>>();
  Polling ws({{sub}});
  auto holders = ws.get_subscriptions();
  ASSERT_EQ(holders.size(), 1u);
  MessageInfo info;
  int value = 0;
  EXPECT_THROW(holders.front().take(nullptr, info), std::invalid_argument);
  EXPECT_TRUE(holders.front().take(&value, info));
  sub.reset();
  EXPECT_FALSE(holders.front().has_message());
  EXPECT_FALSE(holders.front().take(&value, info));
  EXPECT_EQ(ws.wait(0ns).kind(), WaitResultKind::Empty);
  ws.prune_deleted_entities();
  EXPECT_EQ(ws.size_of_subscriptions(), 0u);
}

TEST(WaitSetCore, PollingReentrantRemovalAndTimeout)
{
  auto a = std::make_shared<Sub<int>>();
  auto b = std::make_shared<Sub<int>>();
  Polling ws({a, b});
  a->probe = [&] {
    ws.remove_subscription(a);
    return true;
  };
  b->probe = [] { return false; };
  EXPECT_EQ(ws.wait(0ns).kind(), WaitResultKind::Timeout);
  EXPECT_EQ(ws.size_of_subscriptions(), 1u);
  b->probe = [&] {
    ws.remove_subscription(b);
    return false;
  };
  EXPECT_EQ(ws.wait(0ns).kind(), WaitResultKind::Empty);
}

TEST(WaitSetCore, PollingChecksOnceAtZeroAndUsesDeadlineForPositiveTimeout)
{
  auto sub = std::make_shared<Sub<int>>();
  Polling ws({sub});
  int probes = 0;
  sub->probe = [&] { ++probes; return false; };
  EXPECT_EQ(ws.wait(0ns).kind(), WaitResultKind::Timeout);
  EXPECT_EQ(probes, 1);
  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(ws.wait_for(2ms).kind(), WaitResultKind::Timeout);
  EXPECT_GE(std::chrono::steady_clock::now() - start, 2ms);
  probes = 0;
  sub->probe = [&] { return ++probes == 2; };
  EXPECT_EQ(ws.wait().kind(), WaitResultKind::Ready);
  EXPECT_EQ(probes, 2);
}

TEST(WaitSetCore, PollingReplacementDuringWait)
{
  auto old = std::make_shared<Sub<int>>();
  auto replacement = std::make_shared<Sub<double>>();
  Polling ws({old});
  std::promise<void> started, resume;
  auto ready = started.get_future();
  auto release = resume.get_future();
  old->probe = [&] {
    started.set_value();
    release.wait();
    return false;
  };
  auto result = std::async(std::launch::async, [&] { return ws.wait(2s).kind(); });
  ready.wait();
  ws.remove_subscription(old);
  ws.add_subscription(replacement);
  resume.set_value();
  EXPECT_EQ(result.get(), WaitResultKind::Ready);
}
} // namespace
