[![FastDDS CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-fastdds.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-fastdds.yml)
[![CycloneDDS CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-cyclonedds.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-cyclonedds.yml)
[![Zenoh CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-zenoh.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-zenoh.yml)
[![vsomeip CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-vsomeip.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-vsomeip.yml)
[![macOS CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-macos.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-macos.yml)
[![Adaptive AUTOSAR CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-adaptive-autosar.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-adaptive-autosar.yml)

**[日本語](README_JA.md)**

# LWRCL (LightWeight Rclcpp Compatible Library)

lwrcl is a lightweight communication library with the same API as ROS 2 rclcpp. Code that uses `rclcpp::Node`, publishers/subscriptions, services, timers, parameters and so on builds and runs without a ROS 2 installation.

You choose one of six communication backends at build time:

- **DDS**: CycloneDDS, FastDDS, RTI Connext DDS
- **Zenoh**: talks to ROS 2 `rmw_zenoh_cpp`
- **SOME/IP**: vsomeip
- **Adaptive AUTOSAR**: `ara::com`

The DDS and Zenoh backends talk to ROS 2 nodes directly.

## Contents

- [Features](#features)
- [Backends and Platforms](#backends-and-platforms)
- [Quick Start](#quick-start)
- [Build and Install](#build-and-install)
- [API Usage](#api-usage)
- [Sample Applications](#sample-applications)
- [Tests](#tests)
- [Backend Differences](#backend-differences)
- [Backend-Specific Configuration](#backend-specific-configuration)
- [Performance](#performance)
- [Feature Support](#feature-support)
- [Repository Layout](#repository-layout)

---

## Features

- **rclcpp-compatible API**: the `rclcpp` namespace works as-is, so existing ROS 2 code ports with few changes. Logging macros such as `RCLCPP_INFO` work too.
- **Interoperates with ROS 2**: the DDS and Zenoh backends communicate directly with ROS 2 nodes on the same domain.
- **Lightweight**: the wrapper (`liblwrcl.so`) is about 240–270 KB stripped, about 1/10 of ROS 2 Jazzy's `librclcpp.so` (2.53 MB). The only dependencies are the transport library and yaml-cpp.
- **Low latency**: median one-way latency is roughly 2–4x lower than ROS 2 Jazzy on the same transport (see [Performance](#performance)).
- **Multi-platform**: Linux, macOS, QNX 8.0, Android (NDK) and Yocto (meta-lwrcl).
- **Simulation time**: `use_sim_time` and `/clock` let nodes follow Gazebo or `ros2 bag play --clock`.
- **tf2 / tf2_ros included**: coordinate transforms with no extra dependencies.

---

## Backends and Platforms

| Backend | Transport | Direct ROS 2 interop | Platforms | Install prefix |
|---|---|---|---|---|
| **CycloneDDS** | DDS/RTPS (optional shared memory via iceoryx) | ✅ | Linux / macOS / QNX / Yocto | `/opt/cyclonedds-libs` |
| **FastDDS** | DDS/RTPS (optional shared memory / DataSharing) | ✅ | Linux / macOS / QNX / Android / Yocto | `/opt/fast-dds-libs` |
| **RTI Connext DDS** | DDS/RTPS (commercial, license required) | ✅ | Linux x86_64 (verified with 7.3.0) | `/opt/rtidds-libs` |
| **Zenoh** | Zenoh (compatible with `rmw_zenoh_cpp`) | ✅ (with `rmw_zenoh_cpp`) | Linux / macOS / Android / Yocto | `/opt/zenoh-libs` |
| **vsomeip** | SOME/IP | ❌ (needs a bridge) | Linux / macOS / QNX | `/opt/vsomeip-libs` |
| **Adaptive AUTOSAR** | `ara::com` (DDS / iceoryx / SOME/IP selected at runtime) | ❌ (needs a mapping or bridge) | Linux / macOS / QNX | `/opt/autosar-ap-libs` |

You can install several backends side by side. Each has its own install prefix, and you choose one when you build an application.

---

## Quick Start

The shortest path on Ubuntu with the CycloneDDS backend:

```bash
git clone --recursive https://github.com/tatsuyai713/lwrcl.git
cd lwrcl
./scripts/install_cyclonedds.sh          # installs CycloneDDS (and iceoryx) under /opt
./build_all.sh cyclonedds install        # libraries -> data types -> lwrcl -> samples
```

Run the samples in two terminals:

```bash
./apps/install-cyclonedds/bin/example_class_sub
./apps/install-cyclonedds/bin/example_class_pub
```

It works when the subscriber prints `I heard: 'Hello, world! ...'`.

> If your `~/.bashrc` sources ROS 2's `setup.bash`, disable that line before building. ROS 2 environment variables can interfere with the build.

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

- `<backend>` is one of `cyclonedds`, `fastdds`, `rtidds`, `zenoh`, `vsomeip` or `adaptive-autosar`.
- Passing `clean` as the second argument removes the build directories. Each backend has its own build directories, so you don't need to clean when you switch backends.
- After updating lwrcl, reinstall from the data types on (`build_data_types.sh` → `build_lwrcl.sh` → `build_apps.sh`). If the data types are out of date, `build_lwrcl.sh` stops with "rosgraph_msgs is not installed".

### Installing a Backend

Install the transport library for your backend first. Everything goes under `/opt`.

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

**Zenoh**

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
source "$HOME/rti_connext_dds-7.3.0/resource/scripts/rtisetenv_x64Linux4gcc7.3.0.bash"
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
```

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

### Yocto

`yocto/meta-lwrcl` is a Yocto 6.0 (wrynose) layer with recipes for the CycloneDDS (with iceoryx), FastDDS and Zenoh backends and their middleware, at the versions the install scripts use.

```bash
kas build yocto/kas/lwrcl-qemuarm64.yml
```

See [yocto/README.md](yocto/README.md).

---

## API Usage

`#include "rclcpp/rclcpp.hpp"` gives you the same names as rclcpp. As in ROS 2, message fields are plain member variables that you read and write directly (`msg.data` and so on).

### Node

```cpp
#include "rclcpp/rclcpp.hpp"

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("my_node");
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
```

### Publisher / Subscription

```cpp
auto pub = node->create_publisher<std_msgs::msg::String>("topic", 10);
std_msgs::msg::String msg;
msg.data = "Hello";
pub->publish(msg);

auto sub = node->create_subscription<std_msgs::msg::String>(
    "topic", 10,
    [](std_msgs::msg::String::SharedPtr msg) { std::cout << msg->data << std::endl; });
```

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

### Executors

```cpp
rclcpp::executors::MultiThreadedExecutor executor;
executor.add_node(node);
executor.spin();
```

`SingleThreadedExecutor`, `spin_some()` and `WaitSet` are also available.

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

| Item | FastDDS | CycloneDDS | RTI Connext DDS | Zenoh | vsomeip | Adaptive AUTOSAR |
|---|---|---|---|---|---|---|
| Communication model | DDS/RTPS | DDS/RTPS | DDS/RTPS | Zenoh pub/sub and query | SOME/IP event / method | `ara::com` service / event |
| Underlying API | eProsima Fast DDS | OMG DDS C++ (`dds::`) | RTI Modern C++ | `zenoh-cpp` | COVESA `vsomeip` | `ara::com` proxy / skeleton |
| Topic | DDS topic | DDS topic | DDS topic | Key expression `<domain>/<topic>/<type>/<hash>` | Service ID and event derived from the topic name | Generated service instance and event |
| Service | Request / response topics | Request / response topics | Request / response topics | Zenoh queryable | SOME/IP method | Generated events used as request / response |
| Discovery | DDS | DDS | DDS | Zenoh (scouting / router) and liveliness | SOME/IP-SD | `ara::com` (depends on the binding) |

### Type Generation and Serialization

| Backend | Type generation | Serialization |
|---|---|---|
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

### QoS Coverage

| QoS | FastDDS | CycloneDDS / RTI | Zenoh | vsomeip | Adaptive AUTOSAR |
|---|---|---|---|---|---|
| History / depth | ✅ | ✅ | ✅ | Used as the receive buffer limit | Applied to the receive buffer (transport depends on the binding) |
| Reliability | ✅ | ✅ | ✅ (block or drop under congestion) | Not applied | Depends on the binding / deployment |
| Durability | ✅ | ✅ | ✅ (`TRANSIENT_LOCAL` via the advanced publisher cache) | Not applied | Depends on the binding / deployment |
| Deadline / Lifespan / Liveliness | ✅ | Stored by the API only | Stored by the API only | Stored by the API only | Depends on the deployment |

### Loaned Messages and Zero Copy

Every backend provides `borrow_loaned_message()` and `take_loaned_message()`. However, `can_loan_messages()` only says that the API is usable; it does not guarantee zero copy end to end.

| Backend | Publisher | Subscriber | Conditions |
|---|---|---|---|
| FastDDS | `DataWriter::loan_sample()` (falls back to the heap) | DataReader loan | Depends on the Fast DDS transport, memory settings and type |
| CycloneDDS | Writer loan (falls back to the heap) | `dds::sub::LoanedSamples<T>` | Shared-memory zero copy needs iceoryx and a fixed-size type |
| RTI Connext DDS | `DataWriter::get_loan()` for fixed-size types (falls back to the heap) | `LoanedSamples<T>` | Fixed-size types are generated as `SHMEM_REF`; types with `string` / `sequence` use normal transfer |
| Zenoh / vsomeip | Serialized to CDR and sent | Deserialized directly from the received buffer with no intermediate copy | API compatibility only (not zero copy) |
| Adaptive AUTOSAR | `Allocate()` if the binding supports it, otherwise the heap | `ara::com::SamplePtr<T>` | Depends on the binding |

RTI shared-memory transport is not the same as zero copy. Variable-size types can go over shared memory, but they are serialized and copied. lwrcl keeps the ROS 2 style `std::string` / `std::vector` API, so it doesn't switch to FlatData types.

---

## Backend-Specific Configuration

### Runtime Configuration

| Backend | Main settings |
|---|---|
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

### Conditions

- **Host**: Intel Core i7-14700K (28 threads), Ubuntu 24.04.5 LTS, kernel 7.0.0-44, `scaling_governor=powersave`, desktop session running (measured 2026-12-11).
- **Latency**: C++ ping-pong nodes in one process (`std_msgs::msg::String`, 1 ms period, 10,000 samples, 2,000 warm-up). Pinned to the P-cores with `taskset -c 0-15` to avoid migration between P- and E-cores.
- **Values**: round-trip time ÷ 2 (one way). Ten runs; the highest and lowest outliers were dropped and the middle five averaged.
- **CycloneDDS**: UDP configuration without shared memory.

Absolute values are higher than on a tuned, idle host, so compare columns rather than hosts.

### One-Way Latency

| Metric | lwrcl + CycloneDDS | lwrcl + FastDDS | lwrcl + Zenoh | lwrcl + AUTOSAR (iceoryx) | ROS 2 + CycloneDDS | ROS 2 + FastDDS | ROS 2 + Zenoh |
|---|---:|---:|---:|---:|---:|---:|---:|
| p50 | 16.5 µs | 10.5 µs | **9.6 µs** | 43.8 µs | 37.1 µs | 45.0 µs | 44.0 µs |
| p90 | 31.5 µs | 34.3 µs | **19.6 µs** | 81.3 µs | 62.8 µs | 79.3 µs | 75.9 µs |
| p99 | 74.3 µs | 104.3 µs | **44.4 µs** | 164.8 µs | 114.7 µs | 178.3 µs | 149.0 µs |
| min | 2.1 µs | 3.5 µs | **1.2 µs** | 6.6 µs | 4.7 µs | 6.0 µs | 6.1 µs |

ROS 2 is Jazzy (`rmw_cyclonedds_cpp`, `rmw_fastrtps_cpp` and `rmw_zenoh_cpp` respectively).

- On the same transport, lwrcl has lower latency than ROS 2 at every percentile. At p50 it is about 4.6x lower with Zenoh, 4.3x with FastDDS and 2.2x with CycloneDDS.
- Adaptive AUTOSAR (iceoryx) varied a lot between runs on this host (per-run p50 roughly 14–48 µs).

The latency is low mainly because of how lwrcl is built:

- All subscriptions of a node share one WaitSet, so the spin thread wakes once per message.
- Callbacks are called directly from the spin thread, with no executor in between.
- A per-node mutex keeps callbacks of the same node from running at the same time.

### Size

| Component | lwrcl + CycloneDDS | lwrcl + FastDDS | lwrcl + Zenoh | ROS 2 + CycloneDDS | ROS 2 + FastDDS | ROS 2 + Zenoh |
|---|---:|---:|---:|---:|---:|---:|
| Wrapper (`liblwrcl.so` / `librclcpp.so`) | 256 KB | 268 KB | 248 KB | 2.53 MB | 2.53 MB | 2.98 MB\* |
| Transport runtime | 2.84 MB | 12.88 MB | 14.41 MB | 2.84 MB | 12.88 MB | 14.41 MB |
| **Total** | **3.1 MB** | 13.1 MB | 14.7 MB | 5.4 MB | 15.4 MB | 17.4 MB |

\* `librclcpp.so` (2.53 MB) plus `librmw_zenoh_cpp.so` (449 KB). All sizes are stripped.

<details>
<summary>Size per library and binary</summary>

| File | Release | Stripped |
|---|---:|---:|
| `liblwrcl.so` (CycloneDDS) | 330 KB | 256 KB |
| `liblwrcl.so` (FastDDS) | 344 KB | 268 KB |
| `liblwrcl.so` (Zenoh) | 314 KB | 248 KB |
| `liblwrcl.so` (Adaptive AUTOSAR) | 298 KB | 236 KB |
| `libddsc.so` / `libddscxx.so` (CycloneDDS) | 1.88 MB / 1.56 MB | 1.67 MB / 1.17 MB |
| `libfastdds.so` / `libfastcdr.so` (FastDDS) | 15.61 MB / 131 KB | 12.78 MB / 99 KB |
| `libzenohc.so` (Zenoh) | 17.24 MB | 14.41 MB |
| Benchmark executable (CycloneDDS / FastDDS / Zenoh) | 351 / 227 / 241 KB | 234 / 162 / 174 KB |

</details>

### Memory Usage

A single running node on the FastDDS backend (`lat_lwrcl_fastdds`):

| Metric | Value |
|---|---:|
| VmRSS (physical memory in use) | about 20.4 MB |
| VmSize (virtual memory) | about 327 MB |

VmSize is large because DDS reserves shared-memory segments.

### Raw Transport Performance (CycloneDDS)

CycloneDDS v11.1.0 + iceoryx without lwrcl (`ddsperf -L -D 5`):

| Message size | Latency p50 / p99 | Throughput |
|---|---:|---:|
| 12 bytes | 5.2 µs / 15.2 µs | about 2.20 M msg/s (211 Mb/s) |
| 32 bytes | 2.3 µs / 5.8 µs | about 2.58 M msg/s (661 Mb/s) |
| 256 bytes | 2.5 µs / 17.3 µs | about 2.38 M msg/s (4.88 Gb/s) |

### Build Time and Code Size

A clean build of lwrcl itself (Debug, `$(nproc)` jobs) takes about 7.8 s with CycloneDDS, 8.4 s with FastDDS and 7.6 s with Zenoh.

C/C++ source lines are listed below. Each backend also uses about 2,830 lines of shared code (`common/`).

| Backend | Backend-specific | Total with shared code |
|---|---:|---:|
| CycloneDDS | about 3,500 | about 6,330 |
| FastDDS | about 5,290 | about 8,120 |
| RTI Connext DDS | about 3,420 | about 6,250 |
| Zenoh | about 3,930 | about 6,760 |
| vsomeip | about 2,970 | about 5,800 |
| Adaptive AUTOSAR | about 3,400 | about 6,230 |

### Reproducing

```bash
./benchmarks/latency/build_lwrcl.sh
./benchmarks/latency/build_ros2.sh
./benchmarks/latency/run_all.sh 10        # 10 runs, pinned to CPUs 0-15 by default (change with BENCH_CPUS)
```

See [benchmarks/latency/README.md](benchmarks/latency/README.md) for details.

---

## Feature Support

| Feature | lwrcl | rclcpp |
|---|:---:|:---:|
| Node / namespace | ✅ | ✅ |
| Publisher / subscription | ✅ | ✅ |
| Service / client | ✅ | ✅ |
| Timer (`create_timer` / `create_wall_timer`) | ✅ | ✅ |
| Executors (single / multi-threaded), WaitSet | ✅ | ✅ |
| QoS (history, reliability, durability) | ✅ (coverage depends on the backend) | ✅ |
| QoS (deadline, lifespan, liveliness) | ⚠️ depends on the backend | ✅ |
| QoS presets (`SensorDataQoS`, `ClockQoS`, …) | ✅ | ✅ |
| Parameters (declare / get / set) | ✅ | ✅ |
| Parameter files (YAML), `--ros-args -p` | ✅ | ✅ |
| Time / Duration / Clock / Rate | ✅ | ✅ |
| Simulation time (`use_sim_time`, `/clock`) | ✅ | ✅ |
| Logging (`RCLCPP_DEBUG` to `RCLCPP_ERROR`) | ✅ | ✅ |
| Serialization / deserialization | ✅ | ✅ |
| Loaned messages (zero copy) | ⚠️ depends on the backend, type and transport | ✅ |
| Intra-process communication | ✅ (via the transport) | ✅ |
| tf2 / tf2_ros | ✅ | ✅ |
| Lifecycle nodes | ❌ | ✅ |
| Actions | ❌ | ✅ |
| Components | ❌ | ✅ |
| Topic statistics | ❌ | ✅ |

---

## Repository Layout

```
lwrcl/
├── lwrcl/                       # the library
│   ├── common/                  # shared by all backends (Clock, Timer, QoS, Parameter, rclcpp headers)
│   ├── fastdds/ cyclonedds/ rtidds/ zenoh/ vsomeip/ adaptive-autosar/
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
