// Standalone, single-threaded benchmark of a stable executor graph.
// c++ -O3 -std=c++17 -Ilwrcl/common/include test/src/benchmark_executor_snapshot.cpp
#include "core/executor.hpp"
#include "core/entity_snapshot.hpp"
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <new>

namespace { size_t allocations = 0; }

void *operator new(size_t bytes)
{
  ++allocations;
  if (auto p = std::malloc(bytes ? bytes : 1)) return p;
  throw std::bad_alloc();
}
void operator delete(void *p) noexcept { std::free(p); }
void operator delete(void *p, size_t) noexcept { std::free(p); }

int main()
{
  std::mutex mutex;
  for (size_t n : {1, 4, 8, 9, 16, 64, 256})
  {
    std::vector<std::shared_ptr<int>> nodes;
    for (size_t i = 0; i < n; ++i) nodes.push_back(std::make_shared<int>(1));
    std::shared_ptr<const decltype(nodes)> cache;
    lwrcl::core::EntityList<int> entities;
    for (const auto &node : nodes) entities.push_front(node);
    auto measure = [&](const char *label, auto visit) {
      size_t sum = 0;
      auto cycle = [&] { visit(sum); };
      cycle();
      constexpr size_t loops = 100000;
      const auto start = std::clock();
      const auto base = allocations;
      for (size_t i = 0; i < loops; ++i) cycle();
      const auto elapsed = std::clock() - start;
      if (sum != n * (loops + 1)) std::abort();
      std::printf("%zu %s %.1f CPU-ns/pass %.3f new/pass\n", n, label, elapsed * 1e9 / CLOCKS_PER_SEC / loops,
                  double(allocations - base) / loops);
    };
    measure("nodes", [&](size_t &sum) {
      lwrcl::core::dispatch_nodes(mutex, nodes, cache, [&](const auto &p) { sum += *p; });
    });
    measure("entities", [&](size_t &sum) {
      lwrcl::core::dispatch_entities(mutex, entities, [&](int value) {
        sum += value;
        return true;
      });
    });
  }
}
