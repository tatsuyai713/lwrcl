/**
 * @file test_zenoh_waitset_stop.cpp
 * @brief Regression test: lost wakeup in the Zenoh SubscriberWaitSet::stop()
 *
 * Every Zenoh subscription starts its per-subscription waitset thread in the
 * Subscription constructor and stops it again right away when the node
 * attaches it (attach_node_wakeup() -> stop() -> join()). waitset_loop()
 * checks stop_flag_ in the queue_cv_ predicate under queue_mutex_ and then
 * waits without a timeout. stop() used to set the flag and notify without
 * holding queue_mutex_, so the notify could land between the waiter's check
 * and its wait: the waitset thread then slept forever and the thread calling
 * create_subscription() hung in join().
 *
 * The stress test repeats that start/stop/restart pattern on several threads
 * for a fixed time budget. A worker that makes no progress for the stall
 * timeout is stuck in join(); the test then reports the hang and exits the
 * process, because the stuck threads can never be joined. Without the fix it
 * usually fails within a second; with the fix it passes.
 *
 * Environment overrides:
 *   LWRCL_WAITSET_STRESS_SECONDS  time budget of the stress test (default 3)
 *   LWRCL_WAITSET_STALL_SECONDS   no-progress time that counts as a hang (default 5)
 *   LWRCL_WAITSET_WORKERS         number of worker threads (default: cores, 2..8)
 *
 * Built by test/CMakeLists.txt with DDS_BACKEND=zenoh. It needs only the
 * headers (lwrcl/common/include, lwrcl/zenoh/lwrcl/include, zenoh-c/zenoh-cpp)
 * and gtest; a ThreadSanitizer build works the same way with -fsanitize=thread.
 */
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "subscription.hpp"

using namespace std::chrono_literals;

namespace
{
  struct Msg
  {
    int value = 0;
  };

  using WaitSet = lwrcl::SubscriberWaitSet<Msg>;

  double env_seconds(const char *name, double fallback)
  {
    const char *v = std::getenv(name);
    if (!v || !*v) return fallback;
    const double d = std::atof(v);
    return d > 0.0 ? d : fallback;
  }

  unsigned worker_count()
  {
    if (const char *v = std::getenv("LWRCL_WAITSET_WORKERS"))
    {
      const int n = std::atoi(v);
      if (n > 0) return static_cast<unsigned>(n);
    }
    unsigned n = std::thread::hardware_concurrency();
    if (n < 2) n = 2;
    if (n > 8) n = 8;
    return n;
  }

  // Waits until `pred` holds or `timeout` expires; returns pred().
  template <typename Pred>
  bool wait_until(Pred pred, std::chrono::milliseconds timeout)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (!pred())
    {
      if (std::chrono::steady_clock::now() >= end) return pred();
      std::this_thread::sleep_for(1ms);
    }
    return true;
  }
} // namespace

// The waitset thread dispatches messages, and start() after stop() spawns a
// new thread that dispatches again.
TEST(ZenohWaitSetStop, RestartAfterStopDispatches)
{
  std::atomic<int> received{0};
  WaitSet ws([&received](std::shared_ptr<Msg> m) { received.fetch_add(m ? m->value : 0); },
             nullptr, 10);
  lwrcl::MessageInfo info;

  ws.start();
  ws.push_message(std::make_shared<Msg>(Msg{1}), info);
  EXPECT_TRUE(wait_until([&] { return received.load() == 1; }, 5000ms));

  ws.stop();
  ws.start();
  ws.push_message(std::make_shared<Msg>(Msg{10}), info);
  EXPECT_TRUE(wait_until([&] { return received.load() == 11; }, 5000ms));
  ws.stop();
}

// After attach_node_wakeup() the per-subscription thread is gone: messages
// stay queued for the node and are run by invoke_pending(), and the node's
// pending flag is raised.
TEST(ZenohWaitSetStop, AttachToNodeStopsThreadAndQueues)
{
  std::atomic<int> received{0};
  WaitSet ws([&received](std::shared_ptr<Msg> m) { received.fetch_add(m ? m->value : 0); },
             nullptr, 10);
  auto cv = std::make_shared<std::condition_variable>();
  auto mtx = std::make_shared<std::mutex>();
  auto pending = std::make_shared<std::atomic<bool>>(false);

  ws.start();
  ws.attach_node_wakeup(cv, mtx, pending);
  ws.push_message(std::make_shared<Msg>(Msg{5}), lwrcl::MessageInfo{});
  EXPECT_TRUE(pending->load());
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(received.load(), 0);
  EXPECT_TRUE(ws.invoke_pending());
  EXPECT_EQ(received.load(), 5);
}

// The create_subscription() pattern, repeated: start the waitset thread, then
// stop it immediately (directly and through attach_node_wakeup), with a
// restart in between. A lost wakeup leaves a worker stuck in join() forever.
TEST(ZenohWaitSetStop, StartStopStressDoesNotHang)
{
  const double budget_s = env_seconds("LWRCL_WAITSET_STRESS_SECONDS", 3.0);
  const double stall_s = env_seconds("LWRCL_WAITSET_STALL_SECONDS", 5.0);
  const unsigned workers = worker_count();

  std::atomic<bool> stop_workers{false};
  std::vector<std::unique_ptr<std::atomic<long>>> cycles;
  for (unsigned i = 0; i < workers; ++i) cycles.emplace_back(new std::atomic<long>(0));

  std::vector<std::thread> threads;
  for (unsigned i = 0; i < workers; ++i)
  {
    threads.emplace_back([&stop_workers, counter = cycles[i].get()]() {
      auto cv = std::make_shared<std::condition_variable>();
      auto mtx = std::make_shared<std::mutex>();
      auto pending = std::make_shared<std::atomic<bool>>(false);
      while (!stop_workers.load(std::memory_order_relaxed))
      {
        WaitSet ws([](std::shared_ptr<Msg>) {}, nullptr, 10);
        ws.start();
        ws.stop();
        ws.start(); // restart after stop
        ws.attach_node_wakeup(cv, mtx, pending);
        counter->fetch_add(1, std::memory_order_relaxed);
      }
    });
  }

  const auto t0 = std::chrono::steady_clock::now();
  const auto budget = std::chrono::duration<double>(budget_s);
  const auto stall = std::chrono::duration<double>(stall_s);
  std::vector<long> last(workers, -1);
  std::vector<std::chrono::steady_clock::time_point> last_change(workers, t0);
  while (std::chrono::steady_clock::now() - t0 < budget)
  {
    std::this_thread::sleep_for(50ms);
    const auto now = std::chrono::steady_clock::now();
    for (unsigned i = 0; i < workers; ++i)
    {
      const long c = cycles[i]->load(std::memory_order_relaxed);
      if (c != last[i])
      {
        last[i] = c;
        last_change[i] = now;
      }
      else if (now - last_change[i] >= stall)
      {
        long total = 0;
        for (auto &n : cycles) total += n->load();
        std::fprintf(stderr,
                     "[ FAILED ] SubscriberWaitSet lost wakeup: worker %u made no progress for "
                     "%.1f s after %ld cycles (%ld cycles in total, %u workers): stop() is "
                     "stuck in join()\n",
                     i, stall_s, c, total, workers);
        std::fflush(stderr);
        // The stuck threads can never be joined: end the process here.
        std::_Exit(1);
      }
    }
  }
  stop_workers.store(true);

  // Join with a deadline: a worker stuck in its last cycle is a hang too.
  std::atomic<unsigned> joined{0};
  std::thread joiner([&]() {
    for (auto &t : threads) t.join();
    joined.store(1);
  });
  if (!wait_until([&] { return joined.load() == 1; },
                  std::chrono::milliseconds(static_cast<long>(stall_s * 1000))))
  {
    long total = 0;
    for (auto &n : cycles) total += n->load();
    std::fprintf(stderr,
                 "[ FAILED ] SubscriberWaitSet lost wakeup: a worker did not finish its last "
                 "cycle within %.1f s (%ld cycles in total): stop() is stuck in join()\n",
                 stall_s, total);
    std::fflush(stderr);
    std::_Exit(1);
  }
  joiner.join();

  long total = 0;
  for (auto &n : cycles) total += n->load();
  std::printf("SubscriberWaitSet start/stop cycles: %ld on %u workers in %.1f s, no hang\n",
              total, workers, budget_s);
  EXPECT_GT(total, 0);
}
