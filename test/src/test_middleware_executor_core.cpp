// Test the Fast DDS, Cyclone DDS, RTI and vSomeIP executor loops without SDKs.
#include <gtest/gtest.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <future>
#include <mutex>
#include <thread>
#include "core/dds_callback_scope.hpp"
#include "core/executor.hpp"
#include "core/entity_snapshot.hpp"
#include "core/message_queue.hpp"

using namespace std::chrono_literals;
TEST(DdsCallbackScope, StopDoesNotWaitForCallbackHoldingGroupMutex)
{
  std::mutex group;
  std::unique_lock<std::mutex> owner(group);
  auto waiter = std::async(std::launch::async, [&] {
    std::unique_lock<std::mutex> lock(group, std::defer_lock);
    int checks = 0;
    const bool acquired = lwrcl::detail::lock_dds_callback(lock, [&] { return ++checks == 3; });
    return acquired || lock.owns_lock();
  });
  const auto status = waiter.wait_for(2s);
  owner.unlock();
  ASSERT_EQ(status, std::future_status::ready);
  EXPECT_FALSE(waiter.get());
  EXPECT_TRUE(lwrcl::detail::lock_dds_callback(owner, [] { return false; }));
  EXPECT_TRUE(owner.owns_lock());
}

TEST(EntitySnapshotCore, IterationSurvivesRegistrationChangesAndNullSlots)
{
  for (int count : {0, 1, 2, 8, 9, 64})
  {
    std::mutex mutex;
    lwrcl::core::EntityList<int> entries;
    for (int i = count - 1; i >= 0; --i) entries.push_front(std::make_shared<int>(i));
    int calls = 0;
    const bool work = lwrcl::core::dispatch_entities(mutex, entries, [&](int &value) {
      EXPECT_EQ(value, calls++);
      if (value == 0)
      {
        std::lock_guard<std::mutex> lock(mutex);
        entries.clear();
        entries.push_front(nullptr);
      }
      return value == 0;
    });
    EXPECT_EQ(work, count != 0);
    EXPECT_EQ(calls, count);
    EXPECT_FALSE(lwrcl::core::dispatch_entities(mutex, entries, [](int &) { return true; }));
  }
}

TEST(EntitySnapshotCore, ConcurrentRegistrationKeepsSnapshotsImmutable)
{
  std::mutex mutex;
  lwrcl::core::EntityList<int> entries, removed;
  entries.push_front(std::make_shared<int>(0));
  const lwrcl::core::EntitySnapshot<int> first(mutex, entries);
  auto writer = std::async(std::launch::async, [&] {
    for (int i = 1; i <= 500; ++i)
    {
      std::lock_guard<std::mutex> lock(mutex);
      entries.push_front(std::make_shared<int>(i));
    }
  });
  do
  {
    const lwrcl::core::EntitySnapshot<int> snap(mutex, entries);
    int expected = static_cast<int>(snap.size());
    for (const auto &value : snap) EXPECT_EQ(*value, --expected);
  } while (writer.wait_for(0ms) != std::future_status::ready);
  writer.get();
  const lwrcl::core::EntitySnapshot<int> last(mutex, entries);
  removed.swap(entries);
  removed.push_front(std::make_shared<int>(501));
  EXPECT_TRUE(entries.empty());
  ASSERT_EQ(last.size(), 501u);
  EXPECT_EQ(*last[0], 500);
  EXPECT_EQ(*last[500], 0);
  ASSERT_EQ(first.size(), 1u);
  EXPECT_EQ(*first[0], 0);
}

TEST(MessageQueueCore, PreservesNewestSamplesAndMetadataAcrossRefills)
{
  for (size_t depth : {1u, 2u, 8u, 64u})
  {
    lwrcl::core::MessageQueue<size_t> queue;
    for (int pass = 0; pass < 3; ++pass)
    {
      for (size_t i = 0; i < depth * 2; ++i)
      {
        lwrcl::MessageInfo info;
        info.sequence_number = i;
        auto dropped = queue.push({std::make_shared<size_t>(i), info}, depth);
        if (i < depth) EXPECT_FALSE(dropped);
        else
        {
          ASSERT_TRUE(dropped);
          EXPECT_EQ(*dropped, i - depth);
        }
      }
      ASSERT_EQ(queue.size(), depth);
      for (size_t i = depth; i < depth * 2; ++i)
      {
        auto item = queue.pop();
        ASSERT_TRUE(item.message);
        EXPECT_EQ(*item.message, i);
        EXPECT_EQ(item.info.sequence_number, i);
      }
      EXPECT_TRUE(queue.empty());
    }
  }
}

namespace lwrcl
{
std::atomic<bool> global_stop_flag{false};

struct Node
{
  using SharedPtr = std::shared_ptr<Node>;
  std::atomic<bool> closed_{false}, stopped{false};
  std::function<void()> on_spin, on_poll;
  bool try_spin_some()
  {
    if (!on_poll) return false;
    on_poll();
    return true;
  }
  void stop_spin() { stopped = true; }
  void wait_for_stop()
  {
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (!stopped && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(1ms);
    EXPECT_TRUE(stopped.load());
  }
};
void spin(const Node::SharedPtr &node) { if (node->on_spin) node->on_spin(); }
void spin_some(const Node::SharedPtr &node) { node->try_spin_some(); }

class Executor
{
public:
  virtual ~Executor() = default;
  virtual void add_node(Node::SharedPtr) = 0;
  virtual void remove_node(Node::SharedPtr) = 0;
  virtual void spin() = 0;
  virtual void spin_some() = 0;
  virtual void cancel() = 0;
};

namespace executors
{
#include "core/middleware_executors.inc"
#include "../../lwrcl/common/src/middleware_single_executor.inc"
#include "../../lwrcl/common/src/multi_executor.inc"

TEST(MiddlewareExecutorCore, LargeSnapshotReleasesRemovedNodesAndTracksReplacements)
{
  SingleThreadedExecutor executor;
  int calls = 0;
  for (int i = 0; i < 9; ++i)
  {
    auto node = std::make_shared<Node>();
    node->on_poll = [&] { ++calls; };
    executor.add_node(node);
  }
  auto last = std::make_shared<Node>();
  std::weak_ptr<Node> removed = last;
  last->on_poll = [&] { ++calls; };
  executor.add_node(last);
  executor.spin_some();
  EXPECT_EQ(calls, 10);
  executor.remove_node(last);
  last.reset();
  EXPECT_TRUE(removed.expired());
  auto replacement = std::make_shared<Node>();
  replacement->on_poll = [&] { calls += 100; };
  executor.add_node(replacement);
  executor.spin_some();
  EXPECT_EQ(calls, 119);
  executor.clear();
  executor.spin_some();
  EXPECT_EQ(calls, 119);
}

TEST(MiddlewareExecutorCore, SpinSomeKeepsUnrelatedNodesRunning)
{
  SingleThreadedExecutor executor;
  auto first = std::make_shared<Node>(), last = std::make_shared<Node>();
  auto temporary = std::make_shared<Node>();
  int calls = 0;
  first->on_poll = [&] {
    executor.add_node(temporary);
    executor.remove_node(temporary);
  };
  last->on_poll = [&] { ++calls; };
  executor.add_node(first);
  executor.add_node(last);
  for (int i = 0; i < 3; ++i) executor.spin_some();
  EXPECT_EQ(calls, 3);
}

TEST(MiddlewareExecutorCore, CancelFromCallbackAllowsNextSpin)
{
  auto node = std::make_shared<Node>();
  SingleThreadedExecutor single;
  MultiThreadedExecutor multi;
  for (Executor *executor : std::vector<Executor *>{&single, &multi})
  {
    int calls = 0;
    node->on_spin = node->on_poll = [&] { ++calls; executor->cancel(); };
    executor->add_node(node);
    executor->spin();
    executor->spin();
    EXPECT_EQ(calls, 2);
  }
}

TEST(MiddlewareExecutorCore, ClearFromCallbackSkipsOtherNodesAndAllowsReuse)
{
  auto first = std::make_shared<Node>(), second = std::make_shared<Node>();
  SingleThreadedExecutor executor;
  first->on_poll = [&] { executor.clear(); };
  int calls = 0;
  second->on_poll = [&] { ++calls; executor.cancel(); };
  executor.add_node(first);
  executor.add_node(second);
  executor.spin();
  EXPECT_EQ(calls, 0);
  executor.add_node(second);
  executor.spin();
  EXPECT_EQ(calls, 1);
}

TEST(MiddlewareExecutorCore, CancelDuringNodeStartupIsNotLost)
{
  auto node = std::make_shared<Node>();
  MultiThreadedExecutor executor;
  std::promise<void> started, resume;
  auto resume_future = resume.get_future();
  node->on_spin = [&] {
    started.set_value();
    resume_future.wait();
    // Middleware Node::spin resets the stop flag on entry.
    node->stopped = false;
    node->wait_for_stop();
  };
  executor.add_node(node);
  auto spinning = std::async(std::launch::async, [&] { executor.spin(); });
  started.get_future().wait();
  executor.cancel();
  resume.set_value();
  EXPECT_EQ(spinning.wait_for(1s), std::future_status::ready);
  spinning.get();
}

TEST(MiddlewareExecutorCore, RemovingLastNodeStopsItsWorker)
{
  auto node = std::make_shared<Node>();
  MultiThreadedExecutor executor;
  std::promise<void> started;
  node->on_spin = [&] { started.set_value(); node->wait_for_stop(); };
  executor.add_node(node);
  auto spinning = std::async(std::launch::async, [&] { executor.spin(); });
  started.get_future().wait();
  executor.remove_node(node);
  EXPECT_EQ(spinning.wait_for(1s), std::future_status::ready);
  spinning.get();
}

TEST(MiddlewareExecutorCore, FailureStopsPeersAndReturnsToCaller)
{
  auto first = std::make_shared<Node>(), second = std::make_shared<Node>();
  MultiThreadedExecutor executor;
  std::promise<void> started;
  first->on_spin = [&] { started.set_value(); first->wait_for_stop(); };
  second->on_spin = [&] { started.get_future().wait(); throw std::runtime_error("DDS failure"); };
  executor.add_node(first);
  executor.add_node(second);
  EXPECT_THROW(executor.spin(), std::runtime_error);
  executor.clear();
  executor.add_node(second);
  int calls = 0;
  second->on_spin = [&] { ++calls; executor.clear(); };
  executor.spin();
  EXPECT_EQ(calls, 1);
}

TEST(MiddlewareExecutorCore, OneWorkerServicesSeveralNodesAndStopsAtCancel)
{
  MultiThreadedExecutor executor(1);
  auto first = std::make_shared<Node>(), second = std::make_shared<Node>(), last = std::make_shared<Node>();
  std::vector<int> order;
  first->on_poll = [&] { order.push_back(1); };
  second->on_poll = [&] {
    EXPECT_EQ(executor.get_number_of_threads(), 1);
    order.push_back(2);
    executor.cancel();
  };
  last->on_poll = [&] { order.push_back(3); };
  executor.add_node(first);
  executor.add_node(second);
  executor.add_node(last);
  executor.spin();
  EXPECT_EQ(order, (std::vector<int>{1, 2}));
  EXPECT_FALSE(executor.is_spinning());
}

TEST(MiddlewareExecutorCore, RecursiveDispatchRejectedAndGuardReleased)
{
  SingleThreadedExecutor executor;
  auto node = std::make_shared<Node>();
  node->on_poll = [&] { executor.spin_some(); };
  executor.add_node(node);
  EXPECT_THROW(executor.spin_some(), std::runtime_error);
  node->on_poll = [] {};
  EXPECT_NO_THROW(executor.spin_some());
}
} // namespace executors
} // namespace lwrcl
