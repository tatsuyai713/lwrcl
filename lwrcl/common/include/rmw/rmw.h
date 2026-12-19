// rmw/rmw.h subset provided by LWRCL: real rclcpp.hpp makes it available, so rclcpp code may call it.
// Header-only, so programs built against older prebuilt liblwrcl images need no rebuild for it.
#ifndef LWRCL_RMW_RMW_H_
#define LWRCL_RMW_RMW_H_

// The identifier of the middleware this program runs on, as rmw implementations report it.
// LWRCL Zenoh is wire-compatible with rmw_zenoh_cpp and reports its name. The other LWRCL
// backends report names of their own (there is no ROS 2 rmw with the same behaviour).
inline const char *rmw_get_implementation_identifier()
{
#if defined(LWRCL_NATIVE_IPC)
  return "rmw_lwrcl_native";
#elif defined(LWRCL_ZENOH_PICO)
  return "rmw_lwrcl_zenoh_pico";
#elif defined(LWRCL_ZENOH_HEADER_HPP_)
  return "rmw_zenoh_cpp";
#elif defined(LWRCL_FAST_DDS_HEADER_HPP_)
  return "rmw_lwrcl_fastdds";
#elif defined(LWRCL_CYCLONEDDS_HEADER_HPP_)
  return "rmw_lwrcl_cyclonedds";
#elif defined(LWRCL_RTIDDS_HEADER_HPP_)
  return "rmw_lwrcl_rtidds";
#elif defined(LWRCL_ADAPTIVE_AUTOSAR_HEADER_HPP_)
  return "rmw_lwrcl_adaptive_autosar";
#else
  return "rmw_lwrcl";
#endif
}

#endif  // LWRCL_RMW_RMW_H_
