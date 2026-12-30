// Linux, single-threaded. See benchmarks/latency/README.md.
#include "transport/inprocess.hpp"
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <new>

namespace { size_t allocations = 0; }

void *operator new(size_t bytes)
{
  ++allocations;
  if (void *ptr = std::malloc(bytes ? bytes : 1)) return ptr;
  throw std::bad_alloc();
}
void operator delete(void *ptr) noexcept { std::free(ptr); }
void operator delete(void *ptr, size_t) noexcept { std::free(ptr); }

namespace
{
  struct Directory
  {
    std::string path = "/tmp/lwr-dgram-" + lwrcl::native::unique_id();
    ~Directory()
    {
      std::error_code error;
      std::filesystem::remove_all(path, error);
    }
  };

  template<class T>
  void measure(const char *name, T value)
  {
    using namespace lwrcl::inprocess;
    Directory dir;
    auto a = std::make_shared<Context>(dir.path);
    auto b = std::make_shared<Context>(dir.path);
    const char *topic = "/dgram";
    a->set_route(topic, lwrcl::native::Route::Datagram);
    b->set_route(topic, lwrcl::native::Route::Datagram);
    Node sender(a), receiver(b);
    auto sample = std::make_shared<const T>(std::move(value));
    auto publisher = sender.create_publisher<T>(topic, 1);
    size_t delivered = 0, sender_allocations = 0;
    receiver.create_subscription<T>(topic, 1, [&](const T &msg) {
      if (msg != *sample) std::abort();
      ++delivered;
    });
    auto cycle = [&] {
      const auto start = allocations;
      publisher->publish(sample);
      sender_allocations += allocations - start;
      if (receiver.spin_some() != 1) std::abort();
    };

    constexpr size_t warmup = 500, loops = 5000;
    for (size_t i = 0; i < warmup; ++i) cycle();
    sender_allocations = 0;
    std::array<double, 7> times;
    const auto before = allocations;
    for (auto &time : times)
    {
      const auto start = std::clock();
      for (size_t i = 0; i < loops; ++i) cycle();
      time = 1e9 * (std::clock() - start) / CLOCKS_PER_SEC / loops;
    }
    const auto count = allocations - before;
    if (delivered != warmup + loops * times.size()) std::abort();
    std::sort(times.begin(), times.end());
    std::printf("%s %.1f CPU-ns/cycle %.2f sender-new/cycle %.2f total-new/cycle\n", name, times[times.size() / 2],
                double(sender_allocations) / loops / times.size(), double(count) / loops / times.size());
  }
}

int main()
{
  measure("int", 42);
  measure("string-4096", std::string(4096, 'a'));
  measure("bytes-20000", lwrcl::native::Bytes(20000, 42));
}
