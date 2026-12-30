// Standalone benchmark. Build from the project root with
// c++ -std=c++17 -O3 -DNDEBUG -pthread -Ilwrcl/common/include test/src/benchmark_inprocess.cpp
#include "transport/inprocess.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <new>

namespace
{
  // No additional threads in this local-only graph.
  size_t allocations = 0;
}

void *operator new(size_t bytes)
{
  ++allocations;
  if (auto *ptr = std::malloc(bytes ? bytes : 1)) return ptr;
  throw std::bad_alloc();
}
void operator delete(void *ptr) noexcept { std::free(ptr); }
void operator delete(void *ptr, size_t) noexcept { std::free(ptr); }

namespace
{
  void measure(size_t readers, bool single, bool idle)
  {
    using namespace lwrcl::inprocess;
    Node node(std::make_shared<Context>());
#ifdef LWRCL_BENCHMARK_EVENTFD
    (void)node.wait_set().descriptor();
#endif
    const char *topic = "/robot/camera/reliable_samples";
    auto pub = node.create_publisher<int>(topic, 1);
    auto sample = std::make_shared<const int>(42);
    size_t total = 0;
    for (size_t i = 0; i < readers; ++i)
      node.create_subscription<int>(topic, 1, [&](const int &value) { total += value; });

    auto cycle = [&] {
      if (!idle) pub->publish(sample);
      if (single) node.spin_one();
      else node.spin_some();
    };
    for (int i = 0; i < 2000; ++i) cycle();

    constexpr size_t iterations = 30000;
    std::array<double, 7> times, cpu_times;
    total = 0;
    const auto before = allocations;
    for (size_t run = 0; run < times.size(); ++run)
    {
      const auto cpu_start = std::clock();
      const auto start = std::chrono::steady_clock::now();
      for (size_t i = 0; i < iterations; ++i) cycle();
      const auto elapsed = std::chrono::steady_clock::now() - start;
      cpu_times[run] = 1e9 * (std::clock() - cpu_start) / CLOCKS_PER_SEC / iterations;
      times[run] = std::chrono::duration<double, std::nano>(elapsed).count() / iterations;
    }
    const auto count = allocations - before;
    if (total != (idle ? 0 : iterations * times.size() * readers * 42)) std::abort();
    std::sort(times.begin(), times.end());
    std::sort(cpu_times.begin(), cpu_times.end());
    std::printf("%2zu readers %-18s %7.1f ns/cycle %7.1f CPU-ns/cycle %4.1f new/cycle\n", readers,
                idle ? "idle spin_some" : single ? "publish+spin_one" : "publish+spin_some",
                times[times.size() / 2], cpu_times[cpu_times.size() / 2], double(count) / iterations / times.size());
  }
}

int main()
{
  measure(1, true, false);
  measure(1, false, false);
  measure(1, false, true);
  measure(4, false, true);
  measure(4, false, false);
  measure(8, false, false);
  measure(16, false, false);
}
