// Shared helpers of the per-area rclcpp conformance programs (test/src/rclcpp_conformance/*.cpp).
// Each program is one source that builds against real rclcpp (ROS 2 Jazzy) and against LWRCL
// (Zenoh and Native), prints one line per check and returns non-zero on any failure.
// sdk/tests/rclcpp_conformance/run.sh builds and runs every *.cpp in this folder.
#pragma once

#include <chrono>
#include <cstdio>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"

// Real rclcpp's include guard. LWRCL's rclcpp.hpp uses RCLCPP_HPP_.
#if defined(RCLCPP__RCLCPP_HPP_)
#define CONFORMANCE_REAL_RCLCPP 1
#endif

namespace conformance
{
inline int &failures()
{
  static int value = 0;
  return value;
}
inline int &checks()
{
  static int value = 0;
  return value;
}
inline void section(const char *name) { std::printf("[%s]\n", name); }
inline std::string unique_suffix()
{
  return std::to_string(std::chrono::steady_clock::now().time_since_epoch().count() % 1000000000);
}
// Spins until pred() holds or the timeout runs out.
template <typename NodePtr, typename Pred>
bool spin_until(const NodePtr &node, Pred pred, std::chrono::milliseconds timeout = std::chrono::milliseconds(3000))
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline)
  {
    rclcpp::spin_some(node);
    if (pred()) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  rclcpp::spin_some(node);
  return pred();
}
inline int finish()
{
  std::printf("%d checks, %d failures\n", checks(), failures());
  return failures() == 0 ? 0 : 1;
}
} // namespace conformance

#define CHECK(cond)                                                                 \
  do                                                                                \
  {                                                                                 \
    ++::conformance::checks();                                                      \
    if (cond)                                                                       \
    {                                                                               \
      std::printf("  ok    %s\n", #cond);                                           \
    }                                                                               \
    else                                                                            \
    {                                                                               \
      ++::conformance::failures();                                                  \
      std::printf("  FAIL  %s  (%s:%d)\n", #cond, __FILE__, __LINE__);              \
    }                                                                               \
  } while (0)

#define CHECK_THROWS(expr, exception_type)                                          \
  do                                                                                \
  {                                                                                 \
    bool thrown_ = false;                                                           \
    try                                                                             \
    {                                                                               \
      (void)(expr);                                                                 \
    }                                                                               \
    catch (const exception_type &)                                                  \
    {                                                                               \
      thrown_ = true;                                                               \
    }                                                                               \
    catch (...)                                                                     \
    {                                                                               \
    }                                                                               \
    CHECK(thrown_ && #exception_type);                                              \
  } while (0)
