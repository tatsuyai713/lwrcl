# LwrclNativeSample — lwrcl on Android in pure C++

An Android app written only in C++ (NativeActivity, no Java/Kotlin code)
that runs a ROS 2 style talker and listener on `/chatter` through lwrcl.
The same source builds against the **zenoh** and **Fast DDS** backends.

```
app/src/main/cpp/
├── main.cpp                 # android_main(): rclcpp nodes + executor thread
├── android_platform.hpp/cpp # env setup, multicast lock (JNI from C++), stderr -> logcat
└── CMakeLists.txt           # imports lwrcl from /opt/android/<backend>/<ABI>
```

## 1. Build lwrcl for Android

From the repository root (the NDK is auto-detected from `ANDROID_HOME`,
or set `ANDROID_NDK_HOME`):

```bash
# zenoh  (needs Rust: rustup + cargo; host CycloneDDS for the idlc generator)
./build_all_android.sh zenoh      # -> /opt/android/zenoh/arm64-v8a

# Fast DDS (needs Fast-DDS-Gen on the host: ./scripts/install_fast_dds_gen.sh)
./build_all_android.sh fastdds    # -> /opt/android/fastdds/arm64-v8a
```

Add `x86_64` for the emulator (e.g. `./build_all_android.sh zenoh x86_64`). `ANDROID_API` (default 31) must not
be higher than the app's `minSdk`.

## 2. Build and install the app

Choose the backend in `gradle.properties`:

```properties
lwrcl.backend=zenoh          # or fastdds
lwrcl.androidRoot=/opt/android
lwrcl.abis=arm64-v8a         # e.g. arm64-v8a,x86_64
```

Open this directory in Android Studio, or from the command line (a Gradle
wrapper is created once with a local Gradle installation):

```bash
gradle wrapper
./gradlew installDebug
adb shell am start -n com.example.lwrcl.nativesample/android.app.NativeActivity
adb logcat -s talker listener lwrcl-android lwrcl-stderr
```

The Gradle build copies every `*.so` of `/opt/android/<backend>/<ABI>/lib`
into the APK; `libc++_shared.so` is added by the NDK build.

## 3. Runtime settings (no rebuild needed)

The app reads these system properties at start-up:

| Property | Becomes | Example |
|---|---|---|
| `debug.lwrcl.domain_id` | `ROS_DOMAIN_ID` | `adb shell setprop debug.lwrcl.domain_id 0` |
| `debug.lwrcl.zenoh_router` | `ZENOH_ROUTER` | `adb shell setprop debug.lwrcl.zenoh_router tcp/192.168.1.10:7447` |
| `debug.lwrcl.zenoh_config_override` | `ZENOH_CONFIG_OVERRIDE` | `adb shell setprop debug.lwrcl.zenoh_config_override 'mode="client"'` |

With the zenoh backend, start a router on the PC (`zenohd`, or
`ros2 run rmw_zenoh_cpp rmw_zenohd`) and point `debug.lwrcl.zenoh_router` at it;
ROS 2 nodes using `rmw_zenoh_cpp` then see the Android topics.
The app holds a Wi-Fi multicast lock, so Fast DDS discovery and zenoh
scouting work on Wi-Fi.

## Writing your own app

Write ordinary rclcpp-style C++ in `main.cpp` (or add files to the CMake
target). Any message package from the prefix can be included, e.g.
`#include "geometry_msgs/msg/twist.hpp"`. `RCLCPP_INFO` and friends are
written to logcat with the node name as the tag.
