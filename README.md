**[日本語](README_JA.md)**

# LWRCL (LightWeight Rclcpp Compatible Library)

LWRCL is a **C++17 communication library for running rclcpp-style applications without installing ROS 2**. Run a sensor publisher and a controller on one Linux device, or connect your application to ROS 2 nodes on other machines.

Applications use familiar calls such as `rclcpp::Node`, `create_publisher()`, `create_subscription()` and `RCLCPP_INFO`. To port an existing application, check [API coverage](#feature-support) and rebuild it against the LWRCL headers and libraries.

[Run the first example](#quick-start) · [Compare five profiles](#feature-support) · [Benchmarks](#performance) · [C++ examples](#api-usage)

## Features

Choose a **backend** for communication and a **profile** for the features your application needs. These are independent build settings.

| Goal | Backend | What to check |
|---|---|---|
| Run on one Linux device | `native` | Shares references in-process and uses Unix sockets or shared memory between processes. No direct ROS 2 connection |
| Communicate with ROS 2 over DDS | `cyclonedds`, `fastdds`, `rtidds` | Match domain ID, message type, topic and QoS |
| Connect to ROS 2 over Zenoh | `zenoh` | Use `rmw_zenoh_cpp` on the ROS 2 side and configure the router |
| Integrate with automotive systems | `vsomeip`, `adaptive-autosar` | Match service IDs and deployment settings |

Choose `light` for basic communication, `basic` for YAML configuration or `all` for graph discovery and actions. The default is `all`.

### Performance at a glance

The 2026-12-31 run used ALL and `LWRCL_COMPACT_RELEASE=ON` with five trials per workload. Across 12 same-backend comparisons with ROS 2 Jazzy, LWRCL recorded lower p50 in **10**, lower p99 in **8**, lower CPU in **10** and lower PSS in **12**. **0 of 12** met the 50% target for all five metrics with no skipped or lost messages.

The table shows a 64-byte String at 1 kHz in one process. p50 is median one-way latency and 99% of received samples arrived within p99. CPU is relative to one logical core. PSS apportions shared pages across processes.

| Stack | One-way p50 | One-way p99 | CPU | PSS |
|---|---:|---:|---:|---:|
| ROS 2 Jazzy Cyclone DDS | 27.2 µs | 84.3 µs | 4.49% | 12.00 MiB |
| LWRCL Cyclone DDS | 23.0 µs | 68.9 µs | 3.57% | 5.98 MiB |
| ROS 2 Jazzy Fast DDS | 38.8 µs | 87.4 µs | 6.57% | 23.12 MiB |
| LWRCL Fast DDS | 26.2 µs | 85.7 µs | 3.94% | 17.56 MiB |
| ROS 2 Jazzy Zenoh | 35.4 µs | 97.9 µs | 5.57% | 15.15 MiB |
| LWRCL Zenoh | 19.7 µs | 55.4 µs | 3.14% | 11.57 MiB |

The table covers the application only. [All 12 comparisons, sizes and fixed images](#performance) · [Previous results and router costs](benchmarks/latency/results/final-2026-12-31/README.md) · [Five standard build profiles](#feature-support)

## Quick Start

On Ubuntu 22.04 or 24.04, run a publisher and subscriber in one process. Install Git, CMake 3.16.3 or newer and a C++17 compiler. Use a shell that has not sourced ROS 2’s `setup.bash`. The installer places dependencies under `/opt`.

```bash
git clone --recursive https://github.com/tatsuyai713/lwrcl.git
cd lwrcl
./scripts/install_cyclonedds.sh
./build_all.sh cyclonedds install
export LD_LIBRARY_PATH="/opt/cyclonedds-libs/lib:/opt/cyclonedds/lib:/opt/iceoryx/lib:${LD_LIBRARY_PATH:-}"
./apps/install-cyclonedds/bin/example_class_pubsub_executor
```

Look for `I heard: 'Hello, world! 0'` with an increasing counter. Press `Ctrl+C` to stop. The [example source](apps/lwrcl_example/src/example_class_pubsub_executor.cpp) adds both nodes to one executor.

To test separate processes, open two shells with the same library path. Run `./apps/install-cyclonedds/bin/example_class_sub` in one and `./apps/install-cyclonedds/bin/example_class_pub` in the other.

## Contents

- [Quick start](#quick-start) · [Choose a profile](#lwrcl-runtime-profiles) · [Compare features and library sizes](#feature-support)
- [Platforms](#backends-and-platforms) · [Build and install](#build-and-install) · [Zephyr / STM32](#zephyr--stm32)
- [API usage](#api-usage) · [Samples](#sample-applications) · [Tests](#tests)
- [Backend differences](#backend-differences) · [Configuration](#backend-specific-configuration) · [Performance](#performance) · [Repository layout](#repository-layout)

## LWRCL runtime profiles

Select a cumulative profile in [build step 3](#build-steps). The default is `all`. Backend selection and the TF2 / TF2 ROS build stay unchanged.

| Profile | Features added |
|---|---|
| `light` | Node, pub/sub, services and clients, timers, Rate, QoS, logging, local parameters, SingleThreadedExecutor and MultiThreadedExecutor |
| `basic` | YAML parameter files and ROS `-p` / `--param` arguments |
| `standard` | Manual ROS time overrides and clock jump callbacks |
| `extended` | `use_sim_time` with `/clock` |
| `all` | Graph discovery, actions, lifecycle nodes, components, remote parameter services and events |

After the quick start, use the same Cyclone DDS installation to build LIGHT and export the sources it uses.

```bash
./build_lwrcl.sh cyclonedds install --profile light --src
```

Alternatively set `LWRCL_PROFILE` in the environment or pass `-DLWRCL_PROFILE=light` to CMake. To compile just the runtime in a configured tree, use `cmake --build <build-dir> --target lwrcl` (`lwrcl_native` for Native).

`--src` uses Python 3 and GCC / Clang dependency output to copy the runtime's project sources, headers, included fragments and generated `common/include/lwrcl_profile.hpp` into `lwrcl/build-<backend>-<profile>/src/` (`lwrcl/build-<backend>/src/` for `all`). Each export replaces that directory. This file-level snapshot retains inactive branches inside selected files. It excludes external dependencies, application-only headers, TF and build scripts.

Profiles share the install location. For side-by-side installs use separate `LWRCL_PREFIX` directories with their prerequisites and message types. Rebuild applications after switching profiles. Use `all` for the complete sample suite. Native and Zenoh still need yaml-cpp for transport configuration in smaller profiles.

## Feature Support

The five LWRCL columns correspond to [build profiles](#lwrcl-runtime-profiles). The last column covers ROS 2 Jazzy rclcpp and its companion packages. **✅** available, **❌** excluded or unavailable, **⚠️** backend-dependent.

| Feature | LIGHT | BASIC | STANDARD | EXTENDED | ALL | rclcpp |
| --- | :---: | :---: | :---: | :---: | :---: | :---: |
| Node / namespace | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| Publisher / subscription | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| Service / client | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| Timer (`create_timer` / `create_wall_timer`) | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| SingleThreadedExecutor / WaitSet | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| MultiThreadedExecutor | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| QoS (history, reliability, durability) | ⚠️ | ⚠️ | ⚠️ | ⚠️ | ⚠️ | ✅ |
| QoS (deadline, lifespan, liveliness) | ⚠️ | ⚠️ | ⚠️ | ⚠️ | ⚠️ | ✅ |
| QoS presets | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| Local parameters (declare / get / set) | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| Parameter callbacks and descriptors | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| YAML files and `--ros-args -p` | ❌ | ✅ | ✅ | ✅ | ✅ | ✅ |
| Parameter services, clients and events | ❌ | ❌ | ❌ | ❌ | ⚠️ | ✅ |
| Time / Duration / Clock / Rate | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| Clock jump callbacks | ❌ | ❌ | ✅ | ✅ | ✅ | ✅ |
| Simulation time (`use_sim_time`, `/clock`) | ❌ | ❌ | ❌ | ✅ | ✅ | ✅ |
| Callback groups | ⚠️ | ⚠️ | ⚠️ | ⚠️ | ⚠️ | ✅ |
| Graph queries | ❌ | ❌ | ❌ | ❌ | ⚠️ | ✅ |
| Logging (`RCLCPP_*`, `--log-level`) | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| Serialization / deserialization | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| Loaned messages (zero copy) | ⚠️ | ⚠️ | ⚠️ | ⚠️ | ⚠️ | ✅ |
| Intra-process communication | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| Lifecycle nodes | ❌ | ❌ | ❌ | ❌ | ⚠️ | ✅ |
| Actions | ❌ | ❌ | ❌ | ❌ | ⚠️ | ✅ |
| Components | ❌ | ❌ | ❌ | ❌ | ⚠️ | ✅ |
| Topic statistics | ❌ | ❌ | ❌ | ❌ | ❌ | ✅ |

- Lifecycle, actions, components and remote parameters require `all`. In addition to Zenoh and Native, Fast DDS, Cyclone DDS and vsomeip have been tested with LWRCL peers and dynamically loaded components. These features also passed individually on RTI DDS 7.7.0. See [tests](#tests) for evaluation license limits. Adaptive AUTOSAR requires deployment mappings for the endpoints.
- For Fast DDS, register action types after including the generated header, e.g. `LWRCL_FASTDDS_REGISTER_ACTION(example_interfaces::action::Fibonacci);`. On vsomeip, run the server and client for a given service on separate nodes.
- Graph discovery requires `all`. In smaller profiles node graph queries return empty lists or zero. Zenoh uses the ROS 2 graph. Native uses its IPC directory. Other Linux and macOS backends discover LWRCL processes on the same host, user, backend and domain by default. Remote hosts and external ROS 2 nodes are not automatically discovered by this directory mechanism. See [graph discovery](docs/api_specification.md#graph-discovery).
- QoS enforcement and loaning depend on the transport and message type. Native shares references in-process.
- Parallel Reentrant callbacks require a multi-threaded executor and backend support. Native parameter services are local to Native IPC. Components support static composition and dynamic loading, without container management services.
- TF2 and TF2 ROS are separate from the profiles. Their build still depends on the backend.

**Runtime library file size (KiB)**

| File | LIGHT | BASIC | STANDARD | EXTENDED | ALL | rclcpp |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| As built / packaged | 387.9 | 542.2 | 562.2 | 729.4 | 1,454.4 | 2,595.7 |
| `strip --strip-unneeded` | 285.9 | 437.3 | 453.4 | 577.8 | 1,119.2 | 2,595.7 |

Linux x86-64. LWRCL uses Fast DDS and GCC 13.3 Release (`-Os` for `light`, `-O3` otherwise). The reference is the Jazzy 28.1.24 binary package. Only `liblwrcl.so` and `librclcpp.so` were measured. Dependencies and application template code are excluded. Build flags differ between packages.

**Fast DDS measurements by profile**

Each profile ran five times with a 64-byte String at 1 kHz in one process, separately from the backend comparison. The p50 ranges overlap. Senders missed 7 of 100,000 slots. Every published message arrived. [Trial CSV](benchmarks/latency/results/same-host/profiles.csv)

| Profile | p50 µs | p50 range µs | p99 µs | CPU % | PSS MiB | Received / scheduled |
|---|---:|---:|---:|---:|---:|---:|
| LIGHT | 20.4 | 20.0–24.0 | 75.0 | 3.48 | 16.3 | 20,000 / 20,000 |
| BASIC | 22.0 | 16.1–24.8 | 85.8 | 3.59 | 16.6 | 19,994 / 20,000 |
| STANDARD | 22.3 | 19.2–22.5 | 74.4 | 3.60 | 16.7 | 19,999 / 20,000 |
| EXTENDED | 21.4 | 15.1–25.3 | 87.8 | 3.60 | 16.8 | 20,000 / 20,000 |
| ALL | 22.7 | 22.2–23.9 | 86.4 | 3.74 | 17.3 | 20,000 / 20,000 |

The rclcpp conformance test (`test/src/test_rclcpp_conformance.cpp`) builds the same source against
rclcpp and LWRCL; see [docs/api_specification.md](docs/api_specification.md#8-rclcpp-conformance).

---

## Backends and Platforms

| Backend | Transport | Direct ROS 2 interop | Platforms | Install prefix |
|---|---|---|---|---|
| **Native** | IPC (UDS / SHM) | ❌ | Linux / Yocto | `/opt/native-libs` |
| **CycloneDDS** | DDS/RTPS (optional shared memory via iceoryx) | ✅ | Linux / macOS / QNX / Yocto | `/opt/cyclonedds-libs` |
| **FastDDS** | DDS/RTPS (optional shared memory / DataSharing) | ✅ | Linux / macOS / QNX / Android / Yocto | `/opt/fast-dds-libs` |
| **RTI Connext DDS** | DDS/RTPS (commercial, license required) | ✅ | Linux x86_64 (tested with 7.3.0 and 7.7.0) | `/opt/rtidds-libs` |
| **Zenoh** | Zenoh (compatible with `rmw_zenoh_cpp`) | ✅ (with `rmw_zenoh_cpp`) | Linux / macOS / Android / Yocto | `/opt/zenoh-libs` |
| **[Zenoh-Pico](lwrcl/zenoh-pico/README.md)** | Zenoh TCP + Cyclone DDS CDR | ✅ (`rmw_zenoh_cpp`) | Zephyr / STM32F7, H7, N6 | `lwrcl/zenoh-pico/build/` |
| **vsomeip** | SOME/IP | ❌ (needs a bridge) | Linux / macOS / QNX | `/opt/vsomeip-libs` |
| **Adaptive AUTOSAR** | `ara::com` (DDS / iceoryx / SOME/IP selected at runtime) | ❌ (needs a mapping or bridge) | Linux / macOS / QNX | `/opt/autosar-ap-libs` |

You can install several backends side by side. Each has its own install prefix, and you choose one when you build an application.

---

## Build and Install

### Prerequisites

- CMake 3.16.3 or later and a C++17 compiler
- Linux (Ubuntu 22.04 / 24.04 recommended), macOS (Homebrew), QNX 8.0 SDP or the Android NDK
- The transport library for your backend (the scripts in the next section install it)
- yaml-cpp (bundled as a submodule)

### Build Steps

A build has four steps, and they must run in this order. Each step installs into the backend's prefix (`/opt/<backend>-libs`), and the next step builds against it.

| Step | Script | What it builds |
|---|---|---|
| 1 | `build_libraries.sh <backend> install` | Support libraries such as yaml-cpp |
| 2 | `build_data_types.sh <backend> install` | ROS 2 compatible message types (`std_msgs`, `sensor_msgs`, `geometry_msgs`, `rosgraph_msgs`, …) |
| 3 | `build_lwrcl.sh <backend> install` | lwrcl itself plus tf2 / tf2_ros |
| 4 | `build_apps.sh <backend> [install]` | Sample applications (installed to `apps/install-<backend>/`) |

`./build_all.sh <backend> install` runs steps 1–4 in one go.

- `<backend>` is one of `native`, `cyclonedds`, `fastdds`, `rtidds`, `zenoh`, `vsomeip` or `adaptive-autosar`.
- Passing `clean` as the second argument removes the build directories. Each backend has its own build directories, so you don't need to clean when you switch backends.
- After updating lwrcl, reinstall from the data types on (`build_data_types.sh` → `build_lwrcl.sh` → `build_apps.sh`). If the data types are out of date, `build_lwrcl.sh` stops with "rosgraph_msgs is not installed".

### Installing a Backend

Install the transport library for your backend first. Everything goes under `/opt`.

**Native**

On Linux install `libyaml-cpp-dev` and use a host `idlc` with its C++ plugin. Set `IDLC_PREFIX` for an existing toolchain. The target needs no DDS installation. This builds standalone CDR, generated message types, `liblwrcl_native.so` and the basic examples. The Native build excludes tf2 and FFI.

```bash
./scripts/install_cyclonedds.sh --disable-shm --skip-iceoryx  # only if idlc is missing
./build_all.sh native install
export LD_LIBRARY_PATH=/opt/native-libs/lib
apps/install-native/bin/example_class_pubsub_executor
```

**CycloneDDS**

```bash
./scripts/install_cyclonedds.sh
```

The script checks for iceoryx (shared-memory transport), installs it if it is missing, and builds CycloneDDS with shared memory enabled. To build without shared memory, pass `--skip-iceoryx` or `--disable-shm`.

**FastDDS**

```bash
./scripts/install_fast_dds.sh             # on Arch Linux: install_fast_dds_archlinux.sh
./scripts/install_fast_dds_gen.sh         # fastddsgen type generator
```

```bash
./scripts/install_zenoh.sh
```

Building it needs Rust (`cargo` / `rustc`) and CycloneDDS's `idlc` for type generation, so run `install_cyclonedds.sh` first. The Zenoh backend doesn't use any DDS runtime library.

**vsomeip**

```bash
./scripts/install_cyclonedds.sh           # for idlc
./scripts/install_vsomeip.sh
```

The vsomeip backend uses Boost. CycloneDDS is only used at build time for type generation (`idlc`); there is no runtime dependency on it.

**RTI Connext DDS**

Install RTI Connext DDS separately, then source the environment script for your target architecture before building. Set the license file explicitly; otherwise a different license in the current directory or in `NDDSHOME` may be picked up.

```bash
source "$HOME/rti_connext_dds-7.7.0/resource/scripts/rtisetenv_x64Linux4gcc8.5.0.bash"
export RTI_LICENSE_FILE=/path/to/rti_license.dat
./build_all.sh rtidds install
```

lwrcl doesn't include the RTI SDK or a license.

**Adaptive AUTOSAR**

Install an Adaptive AUTOSAR runtime (for example [Adaptive-AUTOSAR](https://github.com/tatsuyai713/Adaptive-AUTOSAR)) to `/opt/autosar-ap` and CycloneDDS to `/opt/cyclonedds`, then build:

```bash
./build_all.sh adaptive-autosar install
```

For code generation and runtime settings, see [Adaptive AUTOSAR](#adaptive-autosar).

### macOS

Install the build tools with Homebrew, then build the same way as on Linux. Both Apple Silicon and Intel Macs work.

```bash
brew install git openssl@3 automake autoconf libtool bison flex
./scripts/install_boost_macos.sh          # Boost 1.85 (for vsomeip)
./scripts/install_cmake_macos.sh          # pins CMake 3.31.6 (avoids CMake 4 policy errors)

./scripts/install_cyclonedds.sh
./build_all.sh cyclonedds install
```

If libraries are not found at runtime, set `DYLD_LIBRARY_PATH`:

```bash
export DYLD_LIBRARY_PATH=/opt/iceoryx/lib:/opt/cyclonedds/lib:/opt/cyclonedds-libs/lib:${DYLD_LIBRARY_PATH:-}
```

### QNX 8.0

[Build and test QNX 8.0 x86_64 samples in QEMU](qnx/README.md)

On QNX 8.0 x86_64 under QEMU, 29 smoke test groups passed across four backends, covering 86 sample builds and 13 tool builds.

Source the QNX SDP environment, then build with the QNX scripts. Supported backends are `fastdds`, `cyclonedds`, `vsomeip` and `adaptive-autosar`.

```bash
source ~/qnx800/qnxsdp-env.sh
export AUTOSAR_QNX_ARCH=aarch64le         # default: aarch64le

./build_libraries_qnx.sh  <backend> install
./build_data_types_qnx.sh <backend> install
./build_lwrcl_qnx.sh      <backend> install
./build_apps_qnx.sh       <backend> install
```

For Adaptive AUTOSAR, first build the QNX middleware and runtime in the Adaptive-AUTOSAR repository:

```bash
cd ../Adaptive-AUTOSAR
./qnx/scripts/build_libraries_qnx.sh all install
./qnx/scripts/build_autosar_ap_qnx.sh install
```

The install prefix is `/opt/qnx/<backend>-libs` (for example `/opt/qnx/fast-dds-libs`). `deploy_qnx.sh <executable>` copies a built app to the target.

### Android (NDK)

The zenoh and FastDDS backends cross-build for Android and can be used from C++.

```bash
./build_all_android.sh zenoh              # arm64-v8a (default)
./build_all_android.sh fastdds
./build_all_android.sh zenoh x86_64       # for the emulator
ANDROID_NDK_HOME=/opt/android-ndk-r23c ANDROID_ROOT="$HOME/sdk/api19" \
  ./build_all_android.sh zenoh armeabi-v7a --api 19
ANDROID_ROOT="$HOME/sdk/api24" ./build_all_android.sh zenoh armeabi-v7a --api 24
```

For Zenoh, select API 19 or later for ARMv7 and API 21 or later for 64-bit targets.
Set a separate `ANDROID_ROOT` per API to keep multiple SDKs for one ABI.
API 19–23 defaults to TCP and enumerates IPv4 interfaces via ioctl.
Use NDK r23c for API 19–20. Stack traces can be limited if the loader does not expose module information.

- The NDK is found automatically from `ANDROID_HOME`, `~/Android/Sdk` and similar locations, or set it with `ANDROID_NDK_HOME`. Set the API level with `--api <level>` (default 31).
- The install prefix is `/opt/android/<backend>/<ABI>` (change it with `ANDROID_ROOT`). The first run asks for your sudo password once, to make `/opt/android` owned by you.
- The type generators must be installed on the host: CycloneDDS `idlc` and Rust for zenoh, `fastddsgen` for FastDDS.

| Backend | Needed on the host |
|---|---|
| zenoh | NDK, Rust (`rustup` and `cargo`), `idlc` (`/opt/cyclonedds`, or set `IDLC_PREFIX`) |
| fastdds | NDK, git, CMake, `fastddsgen` (`/opt/fast-dds-gen`, or set `FASTDDS_GEN_PREFIX`) |

There are two ways to develop for Android:

- **Native executables run over adb**: executables carry an `$ORIGIN`-relative RUNPATH, so `LD_LIBRARY_PATH` is not needed.

  ```bash
  ./deploy_android.sh zenoh run example_class_pubsub_executor      # pushes the executable and .so files, then runs it
  ZENOH_ROUTER=tcp/192.168.1.10:7447 ./deploy_android.sh zenoh run example_class_sub
  ./apps/advanced/build_and_run_advanced_android.sh zenoh run state_machine_controller
  ```

- **An Android app written only in C++**: `apps/android/LwrclNativeSample` is an Android Studio project that uses NativeActivity (no Java or Kotlin needed). See [apps/android/LwrclNativeSample/README.md](apps/android/LwrclNativeSample/README.md).

On Android, `RCLCPP_*` logs also go to logcat, tagged with the node name.

To run the steps one at a time, use the scripts that mirror the QNX ones: `build_libraries_android.sh`, `build_data_types_android.sh`, `build_lwrcl_android.sh`, `build_apps_android.sh` and `deploy_android.sh`.

### Zephyr / STM32

[LWRCL for Zephyr | STM32F7 / H7 / N6 + Zenoh-Pico](lwrcl/zenoh-pico/README.md) — Build an existing rclcpp application from the repository root on Linux. Replace the IP with your Zenoh router address.

```bash
./lwrcl/zenoh-pico/lwrcl-zephyr setup
./lwrcl/zenoh-pico/lwrcl-zephyr build f767zi executor 192.168.1.10
./lwrcl/zenoh-pico/lwrcl-zephyr build f746zg executor 192.168.1.10
```

Select a board by model using `f746zg`, `f767zi`, `h743zi`, or `n6570_dk`. The NUCLEO-F746ZG exchanged messages in both directions with ROS 2 Jazzy over a direct USB Ethernet connection. [Direct connection and hardware test results](lwrcl/zenoh-pico/README.md#direct-ethernet)

### Yocto

`yocto/meta-lwrcl` is a Yocto 6.0 (wrynose) layer with recipes for the CycloneDDS (with iceoryx), FastDDS, Native IPC and Zenoh backends and their middleware, at the versions the install scripts use.

```bash
kas build yocto/kas/lwrcl-qemuarm64.yml
```

See [yocto/README.md](yocto/README.md).

---

## API Usage

`#include "rclcpp/rclcpp.hpp"` gives you the same names as rclcpp. As in ROS 2, message fields are plain member variables that you read and write directly (`msg.data` and so on).

### Node

This program runs with LIGHT. One node sends a string on `greeting` every 500 ms and logs `Hello` when it receives the message.

```cpp
#include <chrono>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  using String = std_msgs::msg::String;
  auto node = rclcpp::Node::make_shared("greeting_node");
  auto pub = node->create_publisher<String>("greeting", 10);
  auto sub = node->create_subscription<String>(
    "greeting", 10, [](std::shared_ptr<String> msg) {
      RCLCPP_INFO(rclcpp::get_logger("listener"), "%s", msg->data.c_str());
    });
  auto timer = node->create_wall_timer(std::chrono::milliseconds(500), [pub] {
    String msg;
    msg.data = "Hello";
    pub->publish(msg);
  });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
```

To try this with Cyclone DDS, save the program as `greeting.cpp` and run the following in the same shell you used for the quick start.

```bash
prefix=/opt/cyclonedds-libs
dds=/opt/cyclonedds
g++ -std=c++17 greeting.cpp -o greeting -pthread \
  -I"$prefix/include" -I"$dds/include" -I"$dds/include/ddscxx" \
  -L"$prefix/lib" -L"$dds/lib" \
  -llwrcl -lstd_msgs -lrcl_interfaces -lbuiltin_interfaces -lrosgraph_msgs -lddscxx -lddsc
./greeting
```

### Publisher / Subscription

Use the same topic name and type on both sides. The queue depth is `10`. Keep `pub`, `sub` and `timer` alive while `spin()` processes callbacks. See the [sample CMakeLists.txt](apps/lwrcl_example/CMakeLists.txt) for build settings.

### Service / Client

```cpp
using AddTwoInts = example_interfaces::srv::AddTwoInts;

auto service = node->create_service<AddTwoInts>(
    "add_two_ints",
    [](const std::shared_ptr<AddTwoInts::Request> req, std::shared_ptr<AddTwoInts::Response> res) {
      res->sum = req->a + req->b;
    });

auto client = node->create_client<AddTwoInts>("add_two_ints");
```

### Timer

```cpp
// Runs on the node clock (ROS time) and follows simulation time
auto timer = node->create_timer(std::chrono::seconds(1), []() { /* ... */ });

// Always runs on wall time (steady clock)
auto wall_timer = node->create_wall_timer(std::chrono::milliseconds(100), []() { /* ... */ });
```

### QoS

```cpp
auto pub = node->create_publisher<std_msgs::msg::String>("topic", rclcpp::SensorDataQoS());

rclcpp::QoS qos(10);
qos.reliability(rclcpp::QoS::ReliabilityPolicy::RELIABLE);
qos.durability(rclcpp::QoS::DurabilityPolicy::TRANSIENT_LOCAL);
auto pub2 = node->create_publisher<std_msgs::msg::String>("topic", qos);
```

Presets include `SensorDataQoS`, `ClockQoS`, `ServicesQoS` and `ParametersQoS`. How much of a QoS setting actually reaches the transport depends on the backend (see [QoS coverage](#qos-coverage)).

### Parameters

```cpp
int value = node->declare_parameter("my_param", 42);
node->get_parameter("my_param", value);
node->set_parameter(rclcpp::Parameter("my_param", 7));
```

Parameters can be given from outside in these ways, highest priority first:

1. `NodeOptions().parameter_overrides({...})` in code
2. `--ros-args -p name:=value` on the command line
3. `--params-file <file.yaml>` (same format as ROS 2; `/**` sets a value for every node)

Starting with `light`, the typed API (`declare_parameter<T>`, `declare_parameters`), `ParameterDescriptor` checks (read-only, ranges) and the set-parameter callbacks follow rclcpp. All backends share this implementation. See [docs/api_specification.md](docs/api_specification.md#41-node).

All profiles require current `rcl_interfaces` types. Run `./build_data_types.sh <backend> install` first if your types are outdated. In `all`, Zenoh and Native enable parameter services and events by default. On DDS and vsomeip, enable them on individual nodes as needed.

```cpp
rclcpp::NodeOptions options;
options.start_parameter_services(true).start_parameter_event_publisher(true);
auto node = std::make_shared<rclcpp::Node>("controller", options);
```

### Simulation Time (use_sim_time)

A node whose `use_sim_time` parameter is `true` runs on the time published on `/clock` (`rosgraph_msgs/msg/Clock`). Use it with Gazebo or `ros2 bag play --clock`. All backends support it.

```bash
./my_node --ros-args -p use_sim_time:=true
```

```cpp
auto node = rclcpp::Node::make_shared("my_node",
    rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)}));
node->set_parameter(rclcpp::Parameter("use_sim_time", false));   // switch back to system time at runtime
```

- `node->now()` returns 0 until the first `/clock` message arrives.
- `create_timer()` timers and `rclcpp::Rate(hz, node->get_clock())` follow `/clock`: they speed up when the simulation runs faster and stop when it pauses. `create_wall_timer()` and `WallRate` stay on wall time.
- `/clock` is received on a dedicated thread (like rclcpp's clock thread), so time advances even while the node is blocked in `rate.sleep()` or not spinning.
- With Adaptive AUTOSAR, `/clock` must be in the generated topic mapping. The bundled samples use `/clock`, so the default build includes it.

### Logging

```cpp
RCLCPP_INFO(node->get_logger(), "Hello %s", "world");
RCLCPP_WARN(node->get_logger(), "Warning");
RCLCPP_ERROR(node->get_logger(), "Error: %d", code);
```

All rclcpp variants (`_ONCE`, `_EXPRESSION`, `_FUNCTION`, `_SKIPFIRST`, `_THROTTLE`, `_STREAM`, …) are available. The default level is INFO, so `RCLCPP_DEBUG` prints nothing until the level is lowered:

```bash
./my_node --ros-args --log-level debug          # every logger
./my_node --ros-args --log-level my_node:=debug # one logger
LWRCL_LOG_LEVEL=debug ./my_node                 # default level from the environment
```

`Logger::set_level()` changes it in code. printf-style arguments must be trivially copyable: pass `std::string` as `.c_str()`.

The common runtime writes to stdout by default. Set `RCUTILS_LOGGING_USE_STDOUT=0` for stderr. Color is automatic on terminals. Set `RCUTILS_COLORIZED_OUTPUT=0` to disable it or `1` to force it.

### Executors

```cpp
rclcpp::executors::MultiThreadedExecutor executor;
executor.add_node(node);
executor.spin();
```

`SingleThreadedExecutor`, `spin_some()` and `WaitSet` are also available.

Native and Zenoh executors support `add_callback_group()` and `remove_callback_group()`. Their multithreaded executors can run Reentrant callbacks concurrently. Other backends accept callback group options but may serialize callbacks across the node.

Fast DDS, Cyclone DDS, RTI and vSomeIP share an executor implementation. After `cancel()` ends the current spin, you can call `spin()` again. Rebuild applications and libraries together when upgrading because the executor layout has changed.

In `all`, graph queries (`count_publishers`, `count_subscribers`, `get_topic_names_and_types`, `get_node_names`) use the ROS 2 graph on Zenoh. Native discovers LWRCL peers in the same IPC directory. DDS, vsomeip and Adaptive AUTOSAR discover LWRCL peers sharing the same backend, domain and discovery directory. See [docs/api_specification.md](docs/api_specification.md#49-executors).

---

## Sample Applications

The basic samples live in `apps/lwrcl_example/`. `./build_apps.sh <backend> install` installs them to `apps/install-<backend>/bin/`.

| Sample | Shows |
|---|---|
| `example_class_pub` / `example_class_sub` | Publisher / subscriber written as classes |
| `example_class_pubsub_executor` | Pub/sub with an executor |
| `example_spin` | `spin` / `spin_some` |
| `example_timer` | Timer |
| `example_timer_control` | Cancelling and resetting a timer (FastDDS) |
| `example_waitset` | WaitSet |
| `example_service_server` / `example_service_client` | Service / client |
| `example_namespace` | Namespaces (FastDDS) |
| `example_qos_presets` | QoS presets (FastDDS) |
| `example_zero_copy_pub` / `example_zero_copy_sub` | Loaned messages (DDS backends and Adaptive AUTOSAR) |
| `example_sim_clock_pub` | Publishes simulation time on `/clock` (`example_sim_clock_pub 10` for 10x speed) |
| `example_sim_time` | Timer driven by simulation time (`--ros-args -p use_sim_time:=true`) |

`apps/` also contains:

- Image transfer (`ROSTypeImagePubSub*`, `h265_image_transport`)
- Custom message types (`CustomROSTypeDataPublisher`, `ros_msg_example`, `ros_msg_mixed_example`)
- Application examples (`advanced`)

To generate types from `.msg` files, see `ros_msg_example`.

---

## Tests

[![FastDDS CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-fastdds.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-fastdds.yml)
[![Native CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-native.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-native.yml)
[![CycloneDDS CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-cyclonedds.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-cyclonedds.yml)
[![Zenoh CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-zenoh.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-zenoh.yml)
[![vsomeip CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-vsomeip.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-vsomeip.yml)
[![macOS CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-macos.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-macos.yml)
[![Adaptive AUTOSAR CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-adaptive-autosar.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-adaptive-autosar.yml)

After installing the message types, run the command for your backend to check the public API and `--src` output for all five profiles. For RTI DDS, source the SDK environment script first.

```bash
./test/check_profiles.sh fastdds
./test/check_profiles.sh rtidds
```

All five profiles passed on RTI Connext DDS 7.7.0. The evaluation license used for testing allows 12 DataReaders and 12 DataWriters. Remote parameter services and events passed separately. The combined `ServicesAndEvents` test exceeded that limit and failed.

Each backend has a gtest suite:

```bash
./test/run_tests_cyclonedds.sh all
./test/run_tests_fastdds.sh all
./test/run_tests_zenoh.sh all
./test/run_tests_vsomeip.sh all
./test/run_tests_adaptive_autosar.sh all
```

If you installed to a different prefix, run them with `LWRCL_PREFIX=<prefix>`.

There is also a quick smoke test that uses the samples. Add `--no-build` to use what is already built.

```bash
./run_smoke_local.sh --backend cyclonedds
./run_smoke_local.sh --backend fastdds --no-build
```

---

## Backend Differences

Application code is the same on every backend, but what happens on the wire is not. Switching backends changes:

- the libraries you link against;
- discovery;
- serialization;
- how QoS is applied;
- the files needed at deployment;
- the conditions for zero copy.

### Architecture

| Item | Native | FastDDS | CycloneDDS | RTI Connext DDS | Zenoh | vsomeip | Adaptive AUTOSAR |
|---|---|---|---|---|---|---|---|
| Communication model | Same host | DDS/RTPS | DDS/RTPS | DDS/RTPS | Zenoh pub/sub and query | SOME/IP event / method | `ara::com` service / event |
| Underlying API | Linux UDS / SHM | eProsima Fast DDS | OMG DDS C++ (`dds::`) | RTI Modern C++ | `zenoh-cpp` | COVESA `vsomeip` | `ara::com` proxy / skeleton |
| Topic | Topic and type | DDS topic | DDS topic | DDS topic | Key expression `<domain>/<topic>/<type>/<hash>` | Service ID and event derived from the topic name | Generated service instance and event |
| Service | Request / response topics | Request / response topics | Request / response topics | Request / response topics | Zenoh queryable | SOME/IP method | Generated events used as request / response |
| Discovery | IPC directory | DDS | DDS | DDS | Zenoh (scouting / router) and liveliness | SOME/IP-SD | `ara::com` (depends on the binding) |

### Type Generation and Serialization

| Backend | Type generation | Serialization |
|---|---|---|
| Native | `idlc -l cxx` | Standalone CDR or a shared mapping for eligible fixed types |
| FastDDS | `fastddsgen -typeros2` | Fast CDR |
| CycloneDDS | `idlc -l cxx` | CycloneDDS CDR |
| RTI Connext DDS | `rtiddsgen -language C++11 -unboundedSupport` | RTI TypeSupport |
| Zenoh / vsomeip | `idlc -l cxx` | Standalone CDR library extracted from CycloneDDS (`lwrcl_cdr`) |
| Adaptive AUTOSAR | `idlc` plus topic mapping generation | The selected `ara::com` binding |

Generated types follow the ROS 2 conventions on every backend:

- Fields are public member variables.
- `SharedPtr` / `ConstSharedPtr` are available.
- Headers can be included by their `snake_case` names.
- Services have `Request` / `Response`.

Generated types and libraries are not compatible across backends, so don't mix headers or libraries from different backends in one application.

### Fast DDS service compatibility

Upgrade Fast DDS servers before clients. Clients match each reply by writer GUID and sequence number, so clients can share a service and deferred requests can complete out of order. Older servers omit this metadata and their replies are ignored. After a timeout, `client->prune_pending_requests()` releases **all** outstanding requests for that client.

### Serialized buffer ownership

The layout of `SerializedMessage` has changed. Rebuild the library and applications together when upgrading.

- Use the reference from `get_rcl_serialized_message()` to write bytes and set `buffer_length` within capacity. Use `reserve()` to change capacity.
- Keep memory borrowed through `set_buffer()` alive while the message uses it. To transfer ownership to another message, call `release_rcl_serialized_message()`. Releasing a borrowed view copies the data.

### QoS Coverage

| QoS | Native | FastDDS | CycloneDDS / RTI | Zenoh | vsomeip | Adaptive AUTOSAR |
|---|---|---|---|---|---|---|
| History / depth | Receive queue | ✅ | ✅ | ✅ | Used as the receive buffer limit | Applied to the receive buffer (transport depends on the binding) |
| Reliability | Best effort | ✅ | ✅ | ✅ (block or drop under congestion) | Not applied | Depends on the binding / deployment |
| Durability | Volatile | ✅ | ✅ | ✅ (`TRANSIENT_LOCAL` via the advanced publisher cache) | Not applied | Depends on the binding / deployment |
| Deadline / Lifespan / Liveliness | Unsupported | ✅ | ✅ | Stored by the API only | Stored by the API only | Depends on the deployment |

`SystemDefaultsQoS().depth()` returns the RMW default value of 0. LWRCL transports resolve a `KEEP_LAST` depth of 0 to 10 samples. With `KEEP_ALL` and `TRANSIENT_LOCAL`, in-process publishers and Zenoh advanced publishers cache up to 100 recent samples for late joiners.

FastDDS and CycloneDDS accept finite deadlines, liveliness leases and publisher lifespans with seconds from 0 to 2,147,483,647 and nanoseconds from 0 to 999,999,999. Creating an endpoint with a value outside these ranges throws `std::invalid_argument`.

### Loaned Messages and Zero Copy

Every backend provides `borrow_loaned_message()` and `take_loaned_message()`. However, `can_loan_messages()` only says that the API is usable; it does not guarantee zero copy end to end.

| Backend | Publisher | Subscriber | Conditions |
|---|---|---|---|
| Native | Construct eligible loans directly in SHM | Read-only mapping for const callbacks | Self-contained fixed-size IDL, matching ABI and SHM transport |
| FastDDS | `DataWriter::loan_sample()` (falls back to the heap) | DataReader loan | Depends on the Fast DDS transport, memory settings and type |
| CycloneDDS | Writer loan (falls back to the heap) | `dds::sub::LoanedSamples<T>` | Shared-memory zero copy needs iceoryx and a fixed-size type |
| RTI Connext DDS | `DataWriter::get_loan()` for fixed-size types (falls back to the heap) | `LoanedSamples<T>` | Fixed-size types are generated as `SHMEM_REF`; types with `string` / `sequence` use normal transfer |
| Zenoh | Ordinary publishing serializes into shared memory or a heap buffer depending on size and transport support. Eligible fixed-size types can explicitly borrow a shared-memory buffer | Aligned single slices are decoded directly. Other payloads are reassembled in aligned storage. Callbacks that take `const rclcpp::MessageInfo &` see `delivery_path == lwrcl::DeliveryPath::SharedMemory` for samples a peer on the same host sent through shared memory | Needs zenoh-c built with `shared-memory` (the default in `install_zenoh.sh`); lwrcl enables shared memory in its default session config only when locked memory is unlimited (`ulimit -l`, `docker run --ulimit memlock=-1`): otherwise Zenoh cannot lock peer segments and drops their samples. The wire stays CDR, so rmw_zenoh_cpp peers interoperate. One serialization copy remains |
| vsomeip | Serialized to CDR and sent | Deserialized directly from the received buffer with no intermediate copy | API compatibility only: vsomeip has no shared-memory transport, so `can_loan_messages()` is `false` |
| Adaptive AUTOSAR | `Allocate()` if the binding supports it, otherwise the heap | `ara::com::SamplePtr<T>` | Depends on the binding |

RTI shared-memory transport is not the same as zero copy. Variable-size types can go over shared memory, but they are serialized and copied. lwrcl keeps the ROS 2 style `std::string` / `std::vector` API, so it doesn't switch to FlatData types.

---

## Backend-Specific Configuration

### Runtime Configuration

| Backend | Main settings |
|---|---|
| Native | Automatic routing by default. Set `LWRCL_IPC_DIR` for the IPC directory or `LWRCL_NATIVE_CONFIG` for a per-topic YAML file. |
| FastDDS | `/opt/fast-dds-libs/etc/fastdds.xml` is loaded automatically (override with `FASTDDS_DEFAULT_PROFILES_FILE`). Uses shared memory / DataSharing on the same host and UDP between hosts. |
| CycloneDDS | `/opt/cyclonedds-libs/etc/cyclonedds-lwrcl.xml` is loaded automatically (override with `CYCLONEDDS_URI`). For shared memory, start `iox-roudi` first. |
| RTI Connext DDS | RTI QoS profiles, `NDDSHOME`, `CONNEXTDDS_ARCH`, `RTI_LICENSE_FILE` |
| Zenoh | `ZENOH_SESSION_CONFIG_URI` (config file), `ZENOH_ROUTER` (for example `tcp/127.0.0.1:7447`) |
| vsomeip | `VSOMEIP_CONFIGURATION` (JSON) and the routing manager |
| Adaptive AUTOSAR | Generated ARXML / mapping, `ARA_COM_EVENT_BINDING` |

### CycloneDDS Shared Memory (iceoryx)

By default `install_cyclonedds.sh` builds CycloneDDS with shared memory enabled on Linux, macOS and QNX, and the Yocto `cyclonedds` recipe does the same. To use shared memory, start RouDi before running applications:

```bash
export LD_LIBRARY_PATH=/opt/iceoryx/lib:/opt/cyclonedds/lib:/opt/cyclonedds-libs/lib:${LD_LIBRARY_PATH}
iox-roudi
```

- lwrcl loads `cyclonedds-lwrcl.xml` only while RouDi is running. Without RouDi it prints a message and starts CycloneDDS without shared memory, instead of waiting for RouDi.
- Topics with `TRANSIENT_LOCAL` durability (for example `/tf_static`) do not use shared memory: the iceoryx PSMX keeps no history for subscribers that join later, so lwrcl sends them over the network.
- To check zero copy, use a fixed-size type such as `fixedsized_msgs`. Regular ROS messages that contain a `string` or a variable-length array are not zero copy.
- `test_shm_zero_copy` checks that writers loan from shared memory and that plain `publish()` and subscription callbacks go through the shared-memory path (`./test/run_tests_cyclonedds.sh all`).
- To enforce ACLs strictly, reinstall iceoryx:

  ```bash
  ./scripts/install_iceoryx.sh --force --strict-acl
  ./scripts/install_cyclonedds.sh --skip-iceoryx --enable-shm
  ```

- In a container, mount `/dev/shm` as a tmpfs with ACLs (the host kernel must support POSIX ACLs on tmpfs):

  ```bash
  docker run --tmpfs /dev/shm:rw,nosuid,nodev,noexec,size=4g,mode=1777,acl <image>
  ```

### Zenoh

- Ordinary publishes below 4 KiB of CDR skip automatic shared-memory allocation. For variable-size payloads of at least 4 KiB, the publisher selects heap storage when all connected transports report no shared-memory support. Each publisher checks at most every 250 ms. If transport information is unavailable, it still attempts shared memory.
- For heap payloads from 64 KiB to 1 MiB, each publisher may retain one buffer for a matching size. Reuse waits for the last reference to be released and clears all bytes before serialization. Rebuild applications after updating the public headers.

- The backend uses the same scheme as `rmw_zenoh_cpp` (ROS 2 Jazzy): the same key expressions, `@ros2_lv` liveliness tokens, CDR, attachments and REP-2016 `RIHS01` type hashes. Point `ZENOH_ROUTER` at the ROS 2 `rmw_zenohd` router to connect.
- Type hashes are computed at runtime from the type information that `idlc` embeds in generated code. Custom messages and services get the same hash as in ROS 2, so there is no hash table to maintain. A type without type information uses the zero hash (with a warning; lwrcl-to-lwrcl still works). To set one by hand, use `lwrcl::zenoh_compat::register_type_hash()`.
- There is one Zenoh session per process, shared by all nodes.
- `TRANSIENT_LOCAL` needs timestamping, so it is enabled by default (unless you supply your own config with `ZENOH_SESSION_CONFIG_URI`).
- Only `RELIABLE` + `KEEP_ALL` publishers block under congestion; all others drop.
- Service callbacks run on a worker thread per service, and never at the same time as the node's other callbacks.

### vsomeip

The backend derives a service ID and event ID from each topic name and sends messages as SOME/IP events. A routing manager is required even on a single host. Set the configuration file with `VSOMEIP_CONFIGURATION` (test example: `test/vsomeip-test.json`).

### Adaptive AUTOSAR

`build_apps.sh adaptive-autosar` scans the application sources for `create_publisher`, `create_subscription`, `create_service` and `create_client` calls. From them it generates the topic mapping, manifests and proxy / skeleton headers. When you change topics or services, rebuild the application to regenerate them.

The generators are installed to `/opt/autosar-ap/bin` by Adaptive-AUTOSAR (`autosar-generate-comm-manifest`, `autosar-generate-proxy-skeleton`). Generated files go to `/opt/autosar-ap-libs/share/lwrcl/autosar/`.

**Switching transports**

The same executable can switch transports at runtime:

```bash
# DDS (the reference implementation needs the routing manager)
export ARA_COM_EVENT_BINDING=dds
export VSOMEIP_CONFIGURATION=/opt/autosar-ap/configuration/vsomeip-rpi.json
/opt/autosar-ap/bin/autosar_vsomeip_routing_manager &

# iceoryx (shared memory)
export ARA_COM_EVENT_BINDING=iceoryx
iox-roudi &

# SOME/IP
export ARA_COM_EVENT_BINDING=vsomeip
export VSOMEIP_CONFIGURATION=/opt/autosar-ap/configuration/vsomeip-rpi.json
/opt/autosar-ap/bin/autosar_vsomeip_routing_manager &

# then start the applications
apps/install-adaptive-autosar/bin/example_class_sub &
apps/install-adaptive-autosar/bin/example_class_pub
```

With iceoryx, trivially copyable types go over the iceoryx path. Other types automatically fall back to normal typed transfer.

**Main environment variables**

| Variable | Purpose |
|---|---|
| `ARA_COM_EVENT_BINDING` | Runtime transport (`dds` / `iceoryx` / `vsomeip` / `auto`) |
| `ARA_COM_BINDING_MANIFEST` | Manifest used when `ARA_COM_EVENT_BINDING` is not set |
| `ARA_COM_TOPIC_MAPPING` | Topic mapping YAML used at runtime |
| `ARA_COM_REQUIRE_TOPIC_MAPPING=1` | Treat topics missing from the mapping as errors |
| `ARA_COM_DISABLE_TOPIC_MAPPING=1` | Ignore the mapping and use DDS topic names as-is |
| `ARA_COM_ICEORYX_RUNTIME_NAME` / `ARA_COM_ICEORYX_RUNTIME_PREFIX` | iceoryx application name (generated with the PID by default) |
| `AUTOSAR_APP_SOURCE_ROOT` | Application source directory scanned at build time |
| `AUTOSAR_EVENT_BINDING` | Default `event_binding` in generated manifests (default `auto`) |
| `AUTOSAR_GENERATE_BINDING_PROFILES=1` | Also generate one manifest per transport (DDS / iceoryx / vsomeip) |
| `AUTOSAR_COMM_MANIFEST_GENERATOR` / `AUTOSAR_PROXY_SKELETON_GENERATOR` / `AUTOSAR_ARXML_GENERATOR` | Replace the generator commands |

---

## Performance

[Final measurements and history](benchmarks/latency/results/final-2026-12-31/README.md) · [Trial ranges](benchmarks/latency/results/final-2026-12-31/summary.md) · [Fixed images](benchmarks/latency/results/final-2026-12-31/fixed.md) · [Raw data](benchmarks/latency/results/final-2026-12-31/delivery.csv) · [Reproduce](benchmarks/latency/README.md#optimized-matrix)

### ROS 2 Jazzy and LWRCL measurements

The tables compare ROS 2 and LWRCL side by side. The lower value in each pair is bold. We report medians of five trials per condition on logical CPUs 0–15 of an Intel Core i7-14700K, each with one second of warmup and four timed seconds. Latency runs from immediately before publish to callback entry. One publisher and one subscriber use Best Effort, depth 10. String is 64 bytes at 1 kHz and Image is 640×480 mono8 at 30 Hz. IPC uses separate processes on the same host.

CPU and PSS cover the applications. [Zenoh router and RouDi usage](benchmarks/latency/results/final-2026-12-31/summary.md#external-processes) is listed separately. LWRCL and ROS 2 use different Cyclone DDS versions (11.1.0 and 0.10.5) and Fast DDS versions (3.6.3 and 2.14.8).

For Zenoh IPC images, PSS fell from 42.45 to 15.99 MiB and p50 from 1,318 to 1,155 µs. The p99 rose from 2,152 to 2,282 µs. The buffer reuse change added 12,368 bytes to the library. These are medians of three previous and five current runs.

### Latency (µs)

| Backend | Workload | ROS 2 p50 | LWRCL p50 | ROS 2 p99 | LWRCL p99 |
|---|---|---:|---:|---:|---:|
| Cyclone DDS | Local String | 27.2 | **23.0** | 84.3 | **68.9** |
| Cyclone DDS | Local Image | **751.7** | 932.1 | **1110.0** | 1178.5 |
| Cyclone DDS | IPC String | 59.8 | **58.5** | **137.3** | 154.8 |
| Cyclone DDS | IPC Image | 1195.0 | **915.3** | 1460.8 | **1180.1** |
| Fast DDS | Local String | 38.8 | **26.2** | 87.4 | **85.7** |
| Fast DDS | Local Image | 224.0 | **199.6** | 372.8 | **322.7** |
| Fast DDS | IPC String | 63.8 | **52.0** | 177.5 | **131.8** |
| Fast DDS | IPC Image | 427.4 | **370.4** | 626.6 | **535.1** |
| Zenoh | Local String | 35.4 | **19.7** | 97.9 | **55.4** |
| Zenoh | Local Image | 222.9 | **166.6** | 368.9 | **307.7** |
| Zenoh | IPC String | **246.1** | 254.5 | **494.7** | 506.9 |
| Zenoh | IPC Image | 1233.6 | **1155.0** | **2245.5** | 2281.6 |

### CPU usage (%) and memory (MiB)

| Backend | Workload | ROS 2 CPU | LWRCL CPU | ROS 2 PSS | LWRCL PSS |
|---|---|---:|---:|---:|---:|
| Cyclone DDS | Local String | 4.49 | **3.57** | 12.00 | **5.98** |
| Cyclone DDS | Local Image | **2.99** | 3.06 | 12.83 | **7.72** |
| Cyclone DDS | IPC String | **7.73** | 8.65 | 15.38 | **7.50** |
| Cyclone DDS | IPC Image | 5.40 | **3.63** | 18.09 | **11.21** |
| Fast DDS | Local String | 6.57 | **3.94** | 23.12 | **17.56** |
| Fast DDS | Local Image | 1.00 | **0.78** | 24.48 | **18.44** |
| Fast DDS | IPC String | 9.33 | **6.42** | 31.56 | **21.85** |
| Fast DDS | IPC Image | 1.85 | **1.47** | 33.35 | **22.98** |
| Zenoh | Local String | 5.57 | **3.14** | 15.15 | **11.57** |
| Zenoh | Local Image | 0.94 | **0.66** | 43.10 | **12.37** |
| Zenoh | IPC String | 15.25 | **14.79** | 20.07 | **13.08** |
| Zenoh | IPC Image | 3.71 | **3.26** | 49.33 | **15.99** |

### Dependencies and file sizes

These sizes cover the stripped wrappers. [Totals including dependencies](benchmarks/latency/results/final-2026-12-31/summary.md#observed-files) are reported separately.

| Backend | LWRCL KiB | ROS 2 KiB | LWRCL / ROS 2 |
|---|---:|---:|---:|
| Cyclone DDS | 1,266.1 | 2,595.7 | 48.78% |
| Fast DDS | 549.0 | 2,595.7 | 21.15% |
| Zenoh | 642.3 | 2,595.7 | 24.74% |

### Configurations without a matching ROS 2 trial

Native and AUTOSAR have no matching RMW here. AUTOSAR uses iceoryx with its manifest settings. Fixed and Loan are separate image tests that include allocation or borrowing and filling the image.

| Stack | Workload | p50 µs | p99 µs | CPU % | PSS MiB |
|---|---:|---:|---:|---:|---:|
| Adaptive AUTOSAR | IPC Image | 980.2 | 1270.0 | 3.26 | 10.52 |
| Adaptive AUTOSAR | IPC String | 43.0 | 102.6 | 7.08 | 9.60 |
| Adaptive AUTOSAR | Local Image | 940.1 | 1522.3 | 3.17 | 8.12 |
| Adaptive AUTOSAR | Local String | 40.0 | 106.2 | 6.67 | 7.22 |
| Cyclone DDS Fixed | IPC Image | 974.1 | 1379.2 | 3.95 | 11.63 |
| Native | IPC Image | 380.2 | 634.2 | 3.11 | 3.51 |
| Native | IPC String | 30.6 | 69.2 | 4.25 | 2.76 |
| Native | Local Image | 27.9 | 122.1 | 0.24 | 2.66 |
| Native | Local String | 17.1 | 46.4 | 2.55 | 2.22 |
| Native Fixed | IPC Image | 261.2 | 397.3 | 2.82 | 3.03 |
| Native Loan | IPC Image | 241.3 | 366.5 | 2.74 | 2.74 |

### Delivery counts

| Stack | Scheduled | Received | Skipped | Lost | Late |
|---|---:|---:|---:|---:|---:|
| Fast DDS | 41200 | 41199 | 1 | 0 | 0 |
| Zenoh | 41200 | 41198 | 2 | 0 | 10 |
| Cyclone DDS | 41200 | 41197 | 3 | 0 | 4 |
| Native | 41200 | 41199 | 1 | 0 | 1 |
| Adaptive AUTOSAR | 41200 | 41197 | 3 | 0 | 2 |
| ROS 2 Fast DDS | 41200 | 41197 | 3 | 0 | 0 |
| ROS 2 Cyclone DDS | 41200 | 41200 | 0 | 0 | 7 |
| ROS 2 Zenoh | 41200 | 41198 | 2 | 0 | 12 |
| Cyclone DDS Fixed | 600 | 600 | 0 | 0 | 0 |
| Native Fixed | 600 | 600 | 0 | 0 | 0 |
| Native Loan | 600 | 600 | 0 | 0 | 0 |

[Optimization comparisons](benchmarks/latency/results/final-2026-12-31/README.md) · [Five-run baseline](benchmarks/latency/results/same-host/summary.md)

### Build time and source size

Three clean builds of each runtime with two jobs, Release, ALL and LWRCL_COMPACT_RELEASE=ON. Timing includes LTO linking and excludes configuration, IDL generation, dependencies and applications. [CSV](benchmarks/latency/results/final-2026-12-31/build.csv)

| Stack | Median (s) | Range (s) |
|---|---:|---:|
| Native | 5.48 | 5.46–5.88 |
| Cyclone DDS | 9.20 | 9.14–9.63 |
| Fast DDS | 6.19 | 5.91–6.25 |
| Zenoh | 7.01 | 6.84–7.07 |
| Adaptive AUTOSAR | 10.72 | 10.57–10.80 |

The shared code contains 22,124 lines. Counts include comments and blank lines in C/C++ source files, headers and .inc files.

| Backend | Backend-specific lines | Including shared code |
|---|---:|---:|
| Native | 712 | 22,836 |
| Cyclone DDS | 2,325 | 24,449 |
| Fast DDS | 4,035 | 26,159 |
| Zenoh | 5,364 | 27,488 |
| Adaptive AUTOSAR | 2,364 | 24,488 |
| RTI Connext DDS | 2,103 | 24,227 |
| vsomeip | 2,161 | 24,285 |

---

## Repository Layout

```
lwrcl/
├── lwrcl/                       # the library
│   ├── common/                  # shared by all backends (Clock, Timer, QoS, Parameter, rclcpp headers)
│   ├── native/ fastdds/ cyclonedds/ rtidds/ zenoh/ zenoh-pico/ vsomeip/ adaptive-autosar/
│   │                            # per-backend implementations (fastdds also has lwrcl_ffi for Dart)
│   ├── tf2/ tf2_ros/            # coordinate transforms
│   └── CMakeLists.txt
├── data_types/src/              # ROS 2 compatible message types (submodules)
│   ├── ros-data-types-cyclonedds/      # for CycloneDDS / Zenoh / vsomeip / Adaptive AUTOSAR
│   ├── ros-data-types-for-fastdds/
│   └── ros-data-types-for-rtidds/
├── libraries/src/               # yaml-cpp (submodule) and others
├── apps/                        # sample applications (apps/android is an Android Studio project)
├── test/                        # gtest suites and per-backend runners
├── benchmarks/latency/          # latency benchmarks
├── scripts/                     # helper scripts, such as transport installers
├── packages/lwrcl_dart/         # Dart / Flutter FFI bindings (experimental)
├── build_all.sh  build_libraries.sh  build_data_types.sh  build_lwrcl.sh  build_apps.sh
├── *_qnx.sh  *_android.sh       # QNX / Android build and deploy scripts
└── run_smoke_local.sh
```

---

## Dart / Flutter (Experimental)

`packages/lwrcl_dart/` contains Dart FFI bindings (FastDDS backend). The FFI library isn't built by default; build it with:

```bash
BUILD_FFI=ON ./build_lwrcl.sh fastdds install
```

---

## Related Projects

- [Fast-DDS](https://github.com/eProsima/Fast-DDS): eProsima's DDS implementation
- [CycloneDDS](https://github.com/eclipse-cyclonedds/cyclonedds): Eclipse DDS implementation
- [Zenoh](https://github.com/eclipse-zenoh/zenoh-cpp): Eclipse Zenoh C++ API
- [vsomeip](https://github.com/COVESA/vsomeip): COVESA SOME/IP implementation
- [Adaptive-AUTOSAR](https://github.com/tatsuyai713/Adaptive-AUTOSAR): `ara::com` runtime
- [yaml-cpp](https://github.com/jbeder/yaml-cpp): YAML parser
- [geometry2](https://github.com/ros2/geometry2): origin of tf2 / tf2_ros

## License

Apache License 2.0. See [LICENSE](LICENSE).
