#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <iterator>
#include <mutex>
#include <memory>
#include <vector>
#include "core/callback_group.hpp"
#include "core/entity_snapshot.hpp"

namespace lwrcl::core
{
  // Event-driven spin loop for transports that supply a wait primitive.
  class ExecutorSource
  {
  public:
    virtual ~ExecutorSource() = default;
    virtual bool dispatch_pending() = 0;
    virtual void wait_for_events(std::chrono::nanoseconds timeout) = 0;
    virtual void interrupt_wait() = 0;

    template <class Timer, class Timeout>
    void run(const std::atomic<bool> &closed, const std::atomic<bool> &stopped,
             const std::atomic<bool> &shutdown, std::mutex &mutex, const EntityList<Timer> &list,
             Timeout timeout)
    {
      auto running = [&] { return !closed.load() && !stopped.load() && !shutdown.load(); };
      while (running())
      {
        const EntitySnapshot<Timer> timers(mutex, list);
        auto wait = timeout(timers);
        // MultiThreadedExecutor: retry soon after a callback was skipped for a busy group.
        if (::lwrcl::detail::take_skipped_flag()) wait = std::min<decltype(wait)>(wait, std::chrono::milliseconds(1));
        wait_for_events(wait);
        if (!running()) break;
        dispatch_pending();
        for (const auto &timer : timers) timer->execute_if_ready();
      }
    }
  };

  // spin_once() resumes after the last successful callback. An always-ready
  // entity (including a zero-period timer) must not starve its peers. Different
  // executors can concurrently service different groups of the same node.
  template <class Invoke>
  bool dispatch_one(std::atomic<size_t> &cursor, size_t count, Invoke invoke)
  {
    if (count == 0) return false;
    size_t index = cursor.load(std::memory_order_relaxed) % count;
    for (size_t left = count; left != 0; --left)
    {
      if (invoke(index))
      {
        cursor.store(index + 1, std::memory_order_relaxed);
        return true;
      }
      if (++index == count) index = 0;
    }
    return false;
  }

  // Capture only the fields needed during dispatch. Callbacks may change
  // membership, so keep strong references and release the lock before visiting.
  template <class Nodes, class Item, class Project, class Visit>
  void visit_nodes(std::mutex &mutex, const Nodes &nodes,
                   std::shared_ptr<const std::vector<Item>> &cache, Project project, Visit visit)
  {
    std::unique_lock<std::mutex> lock(mutex);
    const size_t count = nodes.size();
    if (!count) return;
    if (count == 1)
    {
      const auto only = project(nodes.front());
      lock.unlock();
      visit(only);
      return;
    }

    constexpr size_t inline_count = 8;
    if (count <= inline_count)
    {
      std::array<Item, inline_count> snapshot;
      std::transform(nodes.begin(), nodes.end(), snapshot.begin(), project);
      lock.unlock();
      for (size_t i = 0; i < count; ++i)
        if (!visit(snapshot[i])) break;
      return;
    }

    // Large graphs reuse an immutable snapshot until a membership change
    // resets the cache under the same mutex. Nested dispatch can safely
    // build a new snapshot while an earlier pass finishes on the old one.
    if (!cache)
    {
      auto next = std::make_shared<std::vector<Item>>();
      next->reserve(count);
      std::transform(nodes.begin(), nodes.end(), std::back_inserter(*next), project);
      cache = std::move(next);
    }
    const auto snapshot = cache;
    lock.unlock();
    for (const auto &item : *snapshot)
      if (!visit(item)) break;
  }

  template <class Nodes, class Dispatch>
  void dispatch_nodes(std::mutex &mutex, const Nodes &nodes,
                      std::shared_ptr<const Nodes> &cache, Dispatch dispatch)
  {
    visit_nodes(mutex, nodes, cache, [](const auto &node) { return node; }, [&](const auto &node) {
      dispatch(node);
      return true;
    });
  }
} // namespace lwrcl::core
