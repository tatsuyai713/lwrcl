#pragma once

#include "lwrcl.hpp"
#include "core/names.hpp"
#include "rclcpp/duration.hpp"

#ifdef LWRCL_ZENOH_PICO
namespace rclcpp
{
  inline bool ok()
  {
    return lwrcl::ok();
  }
  inline bool shutdown()
  {
    lwrcl::shutdown();
    return true;
  }
  inline void init(int argc, char *argv[])
  {
    lwrcl::init(argc, argv);
    lwrcl::core::set_global_arguments(argc, argv);
  }
  inline void init(int argc, const char *const *argv)
  {
    lwrcl::init(argc, const_cast<char **>(argv));
    lwrcl::core::set_global_arguments(argc, argv);
  }
  inline void init(int argc, std::nullptr_t)
  {
    lwrcl::init(argc, static_cast<char **>(nullptr));
  }
} // namespace rclcpp
#else
#include "rclcpp/context.hpp"
#endif

namespace rclcpp
{
  inline bool sleep_for(const Duration &duration)
  {
    lwrcl::sleep_for(duration);
    return lwrcl::ok();
  }
  template <typename Rep, typename Period>
  inline bool sleep_for(const std::chrono::duration<Rep, Period> &duration)
  {
    lwrcl::sleep_for(Duration(duration));
    return lwrcl::ok();
  }
  // The arguments that are not ROS arguments (everything outside --ros-args ... [--]).
  inline std::vector<std::string> remove_ros_arguments(int argc, char const *const *argv)
  {
    std::vector<std::string> out;
    bool in_ros_args = false;
    for (int i = 0; i < argc; ++i)
    {
      if (argv == nullptr || argv[i] == nullptr) continue;
      const std::string arg(argv[i]);
      if (arg == "--ros-args")
      {
        in_ros_args = true;
        continue;
      }
      if (in_ros_args && arg == "--")
      {
        in_ros_args = false;
        continue;
      }
      if (!in_ros_args) out.push_back(arg);
    }
    return out;
  }
} // namespace rclcpp
