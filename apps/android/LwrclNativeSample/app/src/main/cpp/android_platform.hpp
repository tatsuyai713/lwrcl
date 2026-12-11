// Android platform helpers for lwrcl apps written in C++ (no Java/Kotlin).
#pragma once

#include <jni.h>

struct ANativeActivity;

namespace lwrcl_android
{

// Prepare the process environment before rclcpp::init():
//  - TMPDIR / HOME point to the app's private storage (no /tmp on Android)
//  - lwrcl / zenoh settings are read from system properties, which can be
//    set from a PC without rebuilding the app:
//      adb shell setprop debug.lwrcl.domain_id 0                -> ROS_DOMAIN_ID
//      adb shell setprop debug.lwrcl.zenoh_router tcp/192.168.1.10:7447
//                                                              -> ZENOH_ROUTER
//      adb shell setprop debug.lwrcl.zenoh_config_override 'mode="client"'
//                                                              -> ZENOH_CONFIG_OVERRIDE
void configure_environment(ANativeActivity *activity);

// Forward stderr of the process (middleware warnings, errors) to logcat
// (tag "lwrcl-stderr"). RCLCPP_* log macros already write to logcat directly.
void redirect_stderr_to_logcat();

// Holds a WifiManager.MulticastLock while alive. Android drops multicast
// packets without it, which breaks DDS discovery and zenoh scouting.
class MulticastLock
{
public:
  explicit MulticastLock(ANativeActivity *activity);
  ~MulticastLock();
  MulticastLock(const MulticastLock &) = delete;
  MulticastLock &operator=(const MulticastLock &) = delete;

  bool held() const { return lock_ != nullptr; }

private:
  ANativeActivity *activity_;
  jobject lock_ = nullptr;
};

}  // namespace lwrcl_android
