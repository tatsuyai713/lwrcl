#pragma once

#include <atomic>
#include <chrono>
#include <iterator>
#include <mutex>
#include <vector>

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

    template <class TimerList, class Timeout>
    void run(const std::atomic<bool> &closed, const std::atomic<bool> &stopped,
             const std::atomic<bool> &shutdown, std::mutex &mutex, const TimerList &list,
             Timeout timeout)
    {
      std::vector<typename TimerList::value_type> timers;
      auto running = [&] { return !closed.load() && !stopped.load() && !shutdown.load(); };
      while (running())
      {
        {
          std::lock_guard<std::mutex> lock(mutex);
          timers.assign(list.begin(), list.end());
        }
        wait_for_events(timeout(timers));
        if (!running()) break;
        dispatch_pending();
        for (const auto &timer : timers) timer->execute_if_ready();
      }
    }
  };

  // Callbacks may add/remove nodes or cancel the executor.
  template <class Nodes, class Dispatch>
  void dispatch_nodes(std::mutex &mutex, const Nodes &nodes, Dispatch dispatch)
  {
    std::unique_lock<std::mutex> lock(mutex);
    if (nodes.empty()) return;
    if (std::next(nodes.begin()) == nodes.end())
    {
      const auto only = *nodes.begin();
      lock.unlock();
      dispatch(only);
      return;
    }
    auto snapshot = nodes;
    lock.unlock();
    for (const auto &node : snapshot) dispatch(node);
  }
} // namespace lwrcl::core
