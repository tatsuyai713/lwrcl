// Exercise the shared Native / Zenoh executor without middleware dependencies.
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <future>
#include <mutex>
#include <set>
#include <thread>
#include "core/callback_group.hpp"
#include "core/future.hpp"
#include "core/executor.hpp"

using namespace std::chrono_literals;
namespace lwrcl
{
std::atomic<bool> global_stop_flag{false};
volatile std::sig_atomic_t s_signal_status = 0;
bool ok() { return !global_stop_flag; }

struct Node
{
  using SharedPtr = std::shared_ptr<Node>;
  std::atomic<bool> closed_{false}, associated{false};
  std::function<void()> callback;
  std::chrono::nanoseconds last_wait{-1};
  CallbackGroup::SharedPtr group = std::make_shared<CallbackGroup>(CallbackGroupType::MutuallyExclusive);

  auto &get_associated_with_executor_atomic() { return associated; }
  const char *get_fully_qualified_name() { return "/test"; }
  std::vector<CallbackGroup::WeakPtr> lwrcl_callback_groups() { return {group}; }
  bool lwrcl_has_callback_group(const CallbackGroup::SharedPtr &g) { return g == group; }
  bool try_spin_one() { return try_spin_some(); }
  bool try_spin_some()
  {
    if (!callback) return false;
    callback();
    return true;
  }
  void wait_for_work(std::chrono::nanoseconds timeout) { last_wait = timeout; }
  void stop_spin() {}
};

namespace node_interfaces
{
struct NodeBaseInterface
{
  Node::SharedPtr node = std::make_shared<Node>();
  Node::SharedPtr lwrcl_shared_node() { return node; }
};
}
#include "core/executors.inc"
#include "core/spin_future.inc"
#include "../../lwrcl/common/src/executors.inc"

TEST(ExecutorCore, RemovingLastGroupAllowsReentrantNodeDestruction)
{
  for (int others : {0, 8})
  {
    bool destroyed = false;
    executors::SingleThreadedExecutor executor;
    for (int i = 0; i < others; ++i) executor.add_node(std::make_shared<Node>());
    auto node = Node::SharedPtr(new Node, [&](Node *ptr) {
      delete ptr;
      destroyed = true;
      executor.cancel();
    });
    auto group = node->group;
    executor.add_callback_group(group, node);
    node.reset();
    executor.spin_some();
    executor.remove_callback_group(group);
    EXPECT_TRUE(destroyed);
  }
}

TEST(ExecutorCore, LargeSnapshotReleasesRemovedNodesAndTracksReplacements)
{
  executors::SingleThreadedExecutor executor;
  int calls = 0;
  for (int i = 0; i < 9; ++i)
  {
    auto node = std::make_shared<Node>();
    node->callback = [&] { ++calls; };
    executor.add_node(node);
  }
  auto last = std::make_shared<Node>();
  std::weak_ptr<Node> removed = last;
  last->callback = [&] { ++calls; };
  executor.add_node(last);
  executor.spin_some();
  EXPECT_EQ(calls, 10);
  executor.remove_node(last);
  last.reset();
  EXPECT_TRUE(removed.expired());
  auto replacement = std::make_shared<Node>();
  replacement->callback = [&] { calls += 100; };
  executor.add_node(replacement);
  executor.spin_some();
  EXPECT_EQ(calls, 119);
  executor.clear();
  executor.spin_some();
  EXPECT_EQ(calls, 119);
}

TEST(ExecutorCore, SpinSomeKeepsUnrelatedNodesRunning)
{
  executors::SingleThreadedExecutor executor;
  auto first = std::make_shared<Node>(), last = std::make_shared<Node>();
  auto temporary = std::make_shared<Node>();
  int calls = 0;
  first->callback = [&] {
    executor.add_node(temporary);
    executor.remove_node(temporary);
  };
  last->callback = [&] { ++calls; };
  executor.add_node(first);
  executor.add_node(last);
  for (int i = 0; i < 3; ++i) executor.spin_some();
  EXPECT_EQ(calls, 3);
}

TEST(ExecutorCore, TimeoutsDoNotChangeSignOnConversion)
{
  EXPECT_EQ(detail::spin_timeout(std::chrono::milliseconds::max()), std::chrono::nanoseconds::max());
  EXPECT_EQ(detail::spin_timeout(std::chrono::seconds::min()), -1ns);
  EXPECT_EQ(detail::spin_timeout(std::chrono::duration<double, std::nano>(-0.5)), -1ns);
  EXPECT_EQ(detail::spin_timeout(std::chrono::duration<double, std::nano>(0.5)), 0ns);
  auto node = std::make_shared<Node>();
  std::promise<void> ready;
  node->callback = [&] { ready.set_value(); };
  EXPECT_EQ(spin_until_future_complete(node, ready.get_future(), std::chrono::seconds::max()), SUCCESS);
  executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::promise<void> second;
  node->callback = [&] { second.set_value(); };
  EXPECT_EQ(executor.spin_until_future_complete(second.get_future(), std::chrono::milliseconds::max()), SUCCESS);
}

TEST(ExecutorCore, CallbackCanRemoveNodesFromCurrentDispatch)
{
  executors::SingleThreadedExecutor executor;
  auto first = std::make_shared<Node>(), second = std::make_shared<Node>();
  executor.add_node(first);
  executor.add_node(second);
  int calls = 0;
  first->callback = [&] { ++calls; executor.clear(); };
  second->callback = [&] { ADD_FAILURE() << "removed node dispatched"; };
  executor.spin_all(100ms);
  EXPECT_EQ(calls, 1);
}

TEST(ExecutorCore, SpinSomeStopsAtMembershipChangesAcrossSnapshotSizes)
{
  for (int count : {1, 2, 8, 9, 32})
  {
    executors::SingleThreadedExecutor executor;
    int calls = 0;
    for (int i = 0; i < count; ++i)
    {
      auto node = std::make_shared<Node>();
      node->callback = [&, i] {
        EXPECT_EQ(i, calls++);
        if (i == count / 2) executor.clear();
      };
      executor.add_node(node);
    }
    executor.spin_some();
    EXPECT_EQ(calls, count / 2 + 1);
    executor.spin_some();
    EXPECT_EQ(calls, count / 2 + 1);
  }
}

TEST(ExecutorCore, NodeBaseInterfaceOverloads)
{
  executors::SingleThreadedExecutor executor;
  auto base = std::make_shared<node_interfaces::NodeBaseInterface>();
  int calls = 0;
  base->node->callback = [&] { ++calls; };
  executor.spin_node_once(base, 0ns);
  executor.spin_node_some(base);
  EXPECT_FALSE(base->node->associated);
  executor.add_callback_group(base->node->group, base);
  executor.spin_some();
  EXPECT_EQ(calls, 3);
  base.reset();
  EXPECT_THROW(executor.add_node(base), std::invalid_argument);
  EXPECT_THROW(executor.remove_node(base), std::invalid_argument);
}

TEST(ExecutorCore, SpinOnceRotatesAcrossReadyNodes)
{
  executors::SingleThreadedExecutor executor;
  auto first = std::make_shared<Node>(), second = std::make_shared<Node>();
  executor.add_node(first);
  executor.add_node(second);
  int a = 0, b = 0;
  first->callback = [&] { ++a; };
  second->callback = [&] { ++b; };
  executor.spin_once(0ns);
  EXPECT_EQ(a + b, 1);
  executor.spin_once(0ns);
  EXPECT_EQ(a, 1);
  EXPECT_EQ(b, 1);
  executor.spin_some();
  EXPECT_EQ(a, 2);
  EXPECT_EQ(b, 2);
}

TEST(ExecutorCore, WorkerCountBoundedAcrossNodes)
{
  executors::MultiThreadedExecutor executor(2);
  std::mutex mutex;
  std::set<std::thread::id> ids;
  std::set<int> seen;
  for (int i = 0; i < 5; ++i)
  {
    auto node = std::make_shared<Node>();
    node->callback = [&, i] {
      std::lock_guard<std::mutex> lock(mutex);
      ids.insert(std::this_thread::get_id());
      seen.insert(i);
      if (seen.size() == 5) executor.cancel();
    };
    executor.add_node(node);
  }
  executor.spin();
  EXPECT_EQ(ids.size(), 2u);
  EXPECT_EQ(seen.size(), 5u);
}

TEST(ExecutorCore, WorkerFailurePropagatesAndExecutorCanBeReused)
{
  executors::MultiThreadedExecutor executor(ExecutorOptions(), 1, true, 2ms);
  auto node = std::make_shared<Node>();
  executor.add_node(node);
  node->callback = [] { throw std::runtime_error("transport failure"); };
  EXPECT_THROW(executor.spin(), std::runtime_error);
  EXPECT_EQ(node->last_wait, 2ms);
  EXPECT_FALSE(executor.is_spinning());
  node->callback = [&] { executor.cancel(); };
  executor.spin();
}
} // namespace lwrcl
