[![FastDDS CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-fastdds.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-fastdds.yml)
[![CycloneDDS CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-cyclonedds.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-cyclonedds.yml)
[![vsomeip CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-vsomeip.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-vsomeip.yml)
[![Adaptive AUTOSAR CI](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-adaptive-autosar.yml/badge.svg)](https://github.com/tatsuyai713/lwrcl/actions/workflows/ci-adaptive-autosar.yml)

**[日本語版 (Japanese)](README_JA.md)**

# LWRCL (LightWeight Rclcpp Compatible Library)

**A lightweight DDS communication library with an rclcpp-compatible API**

lwrcl provides an API compatible with ROS 2's rclcpp. It supports **CycloneDDS**, **FastDDS**, **RTI Connext DDS**, **vsomeip (SOME/IP)**, and **Adaptive AUTOSAR (ara::com)** as communication backends. The native DDS backends can communicate directly with compatible ROS 2 DDS endpoints without a full ROS 2 installation; SOME/IP and ara::com use their own wire protocols and service models.

---

## Features

- **rclcpp-compatible API** — Uses the `rclcpp` namespace, allowing existing ROS 2 code to be ported with minimal changes. Logging macros such as `RCLCPP_INFO` and `RCLCPP_WARN` are also available.
- **Interoperability with ROS 2** — Native DDS backends communicate with compatible ROS 2 DDS endpoints on the same domain. SOME/IP and ara::com deployments require an appropriate mapping or bridge.
- **Backend selection** — Choose between CycloneDDS, FastDDS, RTI Connext DDS, vsomeip, or Adaptive AUTOSAR at build time. Multiple backends can be installed simultaneously and switched as needed.
- **Minimal dependencies** — Depends only on a DDS library and yaml-cpp, resulting in fast builds.
- **Multi-platform** — Supports Linux (Ubuntu/Debian), macOS (Homebrew), and QNX 8.0.
- **Includes tf2 / tf2_ros** — Bundled coordinate transformation support.

---

## Supported Communication Backends

| Backend | Description |
|-------------------|-------------|
| **CycloneDDS** | Eclipse Foundation open-source implementation. Lightweight. |
| **FastDDS** | By eProsima. Rich QoS options. |
| **RTI Connext DDS** | Commercial DDS implementation using the RTI Modern C++ API and generated TypePlugin support. |
| **vsomeip** | COVESA SOME/IP implementation. Automotive-grade transport without DDS runtime dependency. |
| **Zenoh** | Eclipse Zenoh (`zenoh-cpp` / `zenoh-c`) implementation with ROS 2 `rmw_zenoh_cpp` wire-protocol compatibility (keyexpr, REP-2016 `RIHS01` type hashes, `@ros2_lv` liveliness, CDR payload, and attachment). |
| **Adaptive AUTOSAR** | `ara::com`-based backend (Adaptive-AUTOSAR integration) running on CycloneDDS. |

---

## Backend Implementation and Semantic Differences

The backends expose the same lwrcl/rclcpp-compatible surface API, but they are
not interchangeable at the wire-protocol level. FastDDS, CycloneDDS, and RTI
Connext DDS are native DDS implementations. The vsomeip backend maps the API to
SOME/IP, while the Adaptive AUTOSAR backend maps it to generated `ara::com`
proxy/skeleton events. Selecting a backend therefore changes discovery,
serialization, QoS enforcement, deployment artifacts, and zero-copy behavior—not
only the library linked by the application.

### Architecture Overview

| Property | FastDDS | CycloneDDS | RTI Connext DDS | vsomeip | Adaptive AUTOSAR |
|---|---|---|---|---|---|
| Transport/model | DDS/RTPS | DDS/RTPS | DDS/RTPS | SOME/IP events and methods | `ara::com` services/events |
| Native C++ API used by lwrcl | eProsima Fast DDS API | OMG DDS C++ (`dds::...`) | RTI Modern C++ (`dds::...`, `rti::...`) | COVESA `vsomeip` | AUTOSAR `ara::com` proxy/skeleton API |
| Central runtime entity | `DomainParticipant` | `dds::domain::DomainParticipant` | `dds::domain::DomainParticipant` | `vsomeip::application` | `ara::com` runtime plus generated proxies/skeletons |
| Topic implementation | DDS Topic/DataWriter/DataReader | DDS Topic/DataWriter/DataReader | DDS Topic/DataWriter/DataReader | Hashed service ID plus event/eventgroup | Generated service instance plus event |
| Service implementation | Paired request/response DDS topics | Paired request/response DDS topics | Paired request/response DDS topics | SOME/IP request/response methods | Generated proxy/skeleton events used by the compatibility layer |
| Discovery | DDS participant/endpoint discovery | DDS participant/endpoint discovery | DDS participant/endpoint discovery | SOME/IP-SD | `ara::com` service discovery; binding-specific underneath |
| ROS 2 DDS wire interoperability | Yes, with compatible topic/type/QoS mapping | Yes, with compatible topic/type/QoS mapping | Yes, with compatible topic/type/QoS mapping | No; requires a SOME/IP bridge/gateway | Not automatic; requires a compatible binding/mapping or bridge |
| Runtime license | Open source | Open source | RTI license may be required by the installed bundle | Open source | Depends on the AUTOSAR platform/runtime distribution |

The CycloneDDS and RTI backends are the closest implementations in source
structure because both use the OMG-style `dds::domain`, `dds::pub`, `dds::sub`,
and `dds::topic` APIs. FastDDS implements the same DDS concepts through the
eProsima-specific API. The vsomeip and Adaptive AUTOSAR backends are protocol
adapters rather than alternative DDS implementations.

### Type Generation and Serialization

| Backend | Type/code generator | Generated support | Serialization path |
|---|---|---|---|
| FastDDS | `fastddsgen -typeros2` | Fast DDS TopicDataType/TypeSupport | Fast CDR through generated Fast DDS type support |
| CycloneDDS | `idlc -l cxx` | CycloneDDS C++ topic traits | CycloneDDS CDR implementation |
| RTI Connext DDS | `rtiddsgen -language C++11 -unboundedSupport` | RTI TypeSupport and TypePlugin | `dds::topic::topic_type_support<T>::to_cdr_buffer()` / `from_cdr_buffer()` |
| vsomeip | CycloneDDS-generated ROS type definitions | No DDS runtime type registration | Standalone CycloneDDS CDR serializes into a SOME/IP payload |
| Adaptive AUTOSAR | CycloneDDS ROS types plus lwrcl AUTOSAR mapping generation | Generated `TopicEventProxy<T>` / `TopicEventSkeleton<T>` and manifests | Performed by the selected `ara::com` binding/runtime |

All generated ROS types are normalized to the source-level API expected by
lwrcl: public ROS-style fields, `SharedPtr`/`ConstSharedPtr`, snake-case include
wrappers, and service Request/Response wrappers. RTI code generation needs an
additional patch step because stock `rtiddsgen` emits accessor methods and uses
a default maximum of 100 elements for an unbounded IDL sequence. The RTI type
repository enables `-unboundedSupport` so ROS arrays such as
`sensor_msgs::msg::Image::data` remain truly unbounded.

Generated types are backend-specific ABI artifacts. Do not mix headers or
libraries from `/opt/fast-dds-libs`, `/opt/cyclonedds-libs`,
`/opt/rtidds-libs`, `/opt/vsomeip-libs`, and `/opt/autosar-ap-libs` in one
application binary.

### QoS Semantics

The `rclcpp::QoS` API is available for every backend, but transport enforcement
differs:

| QoS behavior | FastDDS | CycloneDDS | RTI Connext DDS | vsomeip | Adaptive AUTOSAR |
|---|---|---|---|---|---|
| History/depth | Mapped to DDS | Mapped to DDS | Mapped to DDS | Depth bounds the local lwrcl receive buffer | Depth bounds the lwrcl receive buffer; transport behavior is binding-defined |
| Reliability | Mapped to DDS | Mapped to DDS | Mapped to DDS | Not mapped to SOME/IP transport QoS | Binding/deployment-defined |
| Durability | Mapped to DDS | Mapped to DDS | Mapped to DDS | Not mapped | Binding/deployment-defined |
| Deadline/lifespan/liveliness | Mapped by the FastDDS backend | Represented by the API; current Publisher/Subscription mapping focuses on history, reliability, and durability | Represented by the API; current Publisher/Subscription mapping focuses on history, reliability, and durability | API-compatible values only | Deployment/binding-defined |
| Large reliable samples | DDS fragmentation | DDS fragmentation | Reliable fragmented samples use RTI asynchronous publish mode | SOME/IP payload/routing limits apply | Binding-specific limits apply |

RTI Modern C++ QoS objects must be initialized from the owning entity's
configured defaults. The RTI backend therefore starts with
`participant.default_topic_qos()`, `publisher.default_datawriter_qos()`, and
`subscriber.default_datareader_qos()` before applying lwrcl overrides. It also
reuses an existing typed Topic within a participant because RTI rejects a
second Topic assertion with the same name and type.

### Loaned Messages and Zero Copy

`borrow_loaned_message()` and `take_loaned_message()` exist on every backend so
application code remains portable. `can_loan_messages()` means that the API is
available; it does not guarantee an end-to-end zero-copy transport path.

| Backend | Publisher path | Subscriber path | Conditions/limitations |
|---|---|---|---|
| FastDDS | Native `DataWriter::loan_sample()` with heap fallback | Native DataReader loan/return | Actual availability depends on Fast DDS transport, memory policy, and type |
| CycloneDDS | Native writer loan with heap fallback | `dds::sub::LoanedSamples<T>` | Native shared-memory zero copy requires CycloneDDS SHM, iceoryx, and a compatible fixed-size type |
| RTI Connext DDS | Native `DataWriter::get_loan()` for fixed-size generated ROS types, with heap fallback | RTI `dds::sub::LoanedSamples<T>` | Fixed-size IDL is generated as `SHMEM_REF`; strings/sequences use the fallback with the ordinary SHM or network transport |
| vsomeip | Heap message, CDR serialization, then SOME/IP payload | Payload is viewed without an intermediate payload copy, then deserialized into a ROS object | API-compatible loan wrapper, not end-to-end zero copy |
| Adaptive AUTOSAR | `SkeletonEvent::Allocate()` when the binding supports it, otherwise heap fallback | `ara::com::SamplePtr<T>` | Whether this is zero copy depends on the selected `ara::com` binding; mutable access creates a copy |

The RTI type generator classifies each ROS IDL and its included dependencies.
It adds `@transfer_mode(SHMEM_REF)` only when the complete object graph is
fixed-size. `borrow_loaned_message()` then obtains storage with RTI
`DataWriter::get_loan()` and returns an unpublished loan with `discard_loan()`.
A successful `write()` transfers ownership back to RTI. If the type contains a
`string`, `wstring`, or `sequence`, or the RTI loan pool is temporarily
exhausted, lwrcl allocates the portable message on the heap instead.

RTI shared-memory transport and RTI zero-copy transfer are not synonymous.
Ordinary variable-length ROS types can still travel over the shared-memory
transport, but their STL representation is serialized and copied into the
transport buffer. RTI FlatData mutable types can build variable-length data in
a loaned serialized buffer, but they have a Builder/Offset API and are not the
same C++ type as the patched ROS `std::string`/`std::vector` message. Therefore
the backend does not silently substitute FlatData for the public ROS message
type.

### Configuration and Deployment

| Backend | Main runtime configuration | Default install prefix | Important build/runtime requirements |
|---|---|---|---|
| FastDDS | `FASTDDS_DEFAULT_PROFILES_FILE` and Fast DDS XML | `/opt/fast-dds-libs` | Fast DDS, Fast CDR, and generated FastDDS ROS types |
| CycloneDDS | `CYCLONEDDS_URI` and CycloneDDS XML | `/opt/cyclonedds-libs` | CycloneDDS/CycloneDDS-CXX; iceoryx and RouDi for SHM |
| RTI Connext DDS | RTI QoS profiles, `NDDSHOME`, `CONNEXTDDS_ARCH`, and optionally `RTI_LICENSE_FILE` | `/opt/rtidds-libs` | Source the target `rtisetenv` script; the license must match the installed RTI bundle/features |
| vsomeip | vsomeip JSON, routing manager, application/service configuration | `/opt/vsomeip-libs` | Boost and vsomeip at runtime; CycloneDDS `idlc`/CDR pieces are build-time serialization dependencies, not a DDS transport dependency |
| Adaptive AUTOSAR | ARXML plus generated mapping/manifest files; `ARA_COM_EVENT_BINDING` selects `vsomeip`, `dds`, or `iceoryx` | `/opt/autosar-ap-libs` | Adaptive AUTOSAR runtime and generated proxy/skeleton metadata; selected binding dependencies must be installed |

Current project scripts cover Linux/macOS/QNX for FastDDS and CycloneDDS,
Linux/macOS/QNX for vsomeip where its dependencies are available, and
Linux/QNX for Adaptive AUTOSAR. The RTI backend is currently built and tested
with RTI Connext DDS 7.3.0 on x86_64 Linux; additional RTI targets require the
matching licensed RTI architecture package and may need platform-specific build
script additions.

For RTI, `RTI_LICENSE_FILE` should be set explicitly when multiple license
files exist. RTI applications otherwise search the current directory and
`NDDSHOME`, which can select a different license than the intended production
license.

Adaptive AUTOSAR requires more build-time deployment metadata than the other
backends. `build_apps.sh adaptive-autosar` scans publisher, subscription,
service, and client creation sites and generates the mapping, manifest, and
proxy/skeleton header used by the application. Changing a topic or service can
therefore require regenerating and deploying these artifacts.

### Backend Selection Guide

- Choose **CycloneDDS** for a small open-source DDS runtime, ROS 2 wire
  interoperability, and optional iceoryx shared-memory transport.
- Choose **FastDDS** when Fast DDS ecosystem compatibility, its extended QoS
  mapping, or native loan APIs are required.
- Choose **RTI Connext DDS** when deployment already standardizes on RTI,
  commercial tooling/support or RTI interoperability is required, and the RTI
  target package/license is available.
- Choose **vsomeip** for a native SOME/IP deployment where DDS discovery and
  DDS wire compatibility are not required.
- Choose **Adaptive AUTOSAR** when the public communication boundary must be
  `ara::com` and deployment is controlled through AUTOSAR manifests and
  generated proxy/skeleton artifacts.

---

## Feature Comparison

| Feature | lwrcl | rclcpp |
|---------|:-----:|:------:|
| Node | ✅ | ✅ |
| Publisher / Subscription | ✅ | ✅ |
| Service / Client | ✅ | ✅ |
| Timer (create_timer / create_wall_timer) | ✅ | ✅ |
| Executor (Single / Multi-threaded) | ✅ | ✅ |
| QoS (Reliability, Durability, History) | ✅ (backend-dependent mapping) | ✅ |
| QoS (Deadline, Lifespan, Liveliness) | ⚠️ Backend-dependent | ✅ |
| QoS Presets (SensorDataQoS, etc.) | ✅ | ✅ |
| Parameter (declare, get, set) | ✅ | ✅ |
| Parameter File (YAML) / `--ros-args -p` | ✅ | ✅ |
| Zero Copy (Loaned Messages) | ⚠️ Backend/type/transport-dependent | ✅ |
| WaitSet | ✅ | ✅ |
| Namespace Support | ✅ | ✅ |
| Time / Duration / Clock / Rate | ✅ | ✅ |
| Simulation Time (use_sim_time, /clock) | ✅ | ✅ |
| Logging (DEBUG, INFO, WARN, ERROR) | ✅ | ✅ |
| Serialization / Deserialization | ✅ | ✅ |
| tf2 / tf2_ros | ✅ | ✅ |
| Lifecycle Node | ❌ | ✅ |
| Action | ❌ | ✅ |
| Component | ❌ | ✅ |
| Topic Statistics | ❌ | ✅ |
| Intra-process Communication | ✅ (DDS-dependent) | ✅ |

---

## Performance Benchmarks

All numbers were measured on an **x86\_64 Linux host** (Intel Core i7-14700K, 28 threads, Ubuntu 24.04.5 LTS, kernel 7.0.0-44-generic).
Latency tests use a C++ intra-process ping-pong node (`std_msgs::msg::String`, 1 ms timer, 10 000 samples, 2 000 warm-up samples).
Numbers are **round-trip time ÷ 2** (one-way). Each result is the **mean of the middle 5 out of 10 independent runs** (trimmed mean excluding the lowest and highest outliers).

### 1. Library and Binary Size

| Component | File | Size (Release) | Size (stripped) |
|-----------|------|---------------:|----------------:|
| lwrcl wrapper | `liblwrcl.so` (CycloneDDS) | 330 KB | **256 KB** |
| lwrcl wrapper | `liblwrcl.so` (FastDDS) | 344 KB | **268 KB** |
| lwrcl wrapper | `liblwrcl.so` (Zenoh) | 314 KB | **248 KB** |
| lwrcl wrapper | `liblwrcl.so` (Adaptive AUTOSAR) | 298 KB | **236 KB** |
| CycloneDDS runtime | `libddsc.so` | 1.88 MB | 1.67 MB |
| CycloneDDS C++ binding | `libddscxx.so` | 1.56 MB | 1.17 MB |
| FastDDS runtime | `libfastdds.so` | 15.61 MB | 12.78 MB |
| FastCDR runtime | `libfastcdr.so` | 131 KB | 99 KB |
| Zenoh runtime | `libzenohc.so` | 17.24 MB | 14.41 MB |
| Application binary | `lat_lwrcl_cyclone` (CycloneDDS) | 351 KB | **234 KB** |
| Application binary | `lat_lwrcl_fastdds` (FastDDS) | 227 KB | **162 KB** |
| Application binary | `lat_lwrcl_zenoh` (Zenoh) | 241 KB | **174 KB** |

> The lwrcl wrapper itself (`liblwrcl.so`) is only **~236–268 KB stripped** (roughly **1/10** the size of ROS 2 Jazzy `librclcpp.so` at 2.53 MB) — a thin layer on top of the underlying DDS runtime. A standalone pub/sub application binary is **~160–235 KB stripped**.

### 2. Runtime Memory Footprint

Measured for a single intra-process node (`lat_lwrcl_fastdds`, FastDDS backend) during operation:

| Metric | Value |
|--------|------:|
| VmRSS (Resident Set Size) | **~20.4 MB** |
| VmSize (Virtual Memory) | ~327 MB\* |

\* Virtual memory includes DDS shared-memory region reservations; only the RSS figure reflects actual physical memory usage.

### 3. End-to-End Latency (Callback API Comparison)

Measured with a C++ intra-process ping-pong node (`std_msgs::msg::String`, 1 ms timer,
10 000 samples, 2 000 warm-up samples, pinned to P-cores `taskset -c 0-15` to avoid P/E-core migration jitter).
Numbers are **round-trip time ÷ 2** (one-way latency).
Each value is the **mean of the middle 5 out of 10 independent runs** on the same host.

| Metric | lwrcl + CycloneDDS | lwrcl + FastDDS | lwrcl + Zenoh | lwrcl + Adaptive AUTOSAR (iceoryx) | ROS 2 Jazzy + CycloneDDS | ROS 2 Jazzy + FastDDS | ROS 2 Jazzy + Zenoh |
|--------|-------------------:|----------------:|--------------:|-----------------------------------:|------------------------:|---------------------:|--------------------:|
| p50    | ~16.5 µs           | ~10.5 µs        | **~9.6 µs**   | ~43.8 µs                           | ~37.1 µs                | ~45.0 µs             | ~44.0 µs            |
| p90    | ~31.5 µs           | ~34.3 µs        | **~19.6 µs**  | ~81.3 µs                           | ~62.8 µs                | ~79.3 µs             | ~75.9 µs            |
| p99    | ~74.3 µs           | ~104.3 µs       | **~44.4 µs**  | ~164.8 µs                          | ~114.7 µs               | ~178.3 µs            | ~149.0 µs           |
| Min    | ~2.1 µs            | ~3.5 µs         | **~1.2 µs**   | ~6.6 µs                            | ~4.7 µs                 | ~6.0 µs              | ~6.1 µs             |

> All subscriptions in a node share a single **unified Node-level WaitSet** — their
> `ReadCondition`s are aggregated so the spin thread wakes exactly once per delivery.
> Callbacks are invoked directly in the spin thread (no executor channel hop).
> A per-node mutex serializes concurrent callbacks.
>
> Under identical default transport conditions on P-cores (re-measured 2026-12-11; plain UDP CycloneDDS config, `scaling_governor=powersave`, desktop session running — absolute numbers are higher than an idle tuned host, compare columns rather than across hosts):
> - **lwrcl + Zenoh** is the fastest configuration at every percentile: p50 **~9.6 µs**, p90 **~19.6 µs**, p99 **~44.4 µs**, Min **~1.2 µs** — about **4.6×** lower p50 than ROS 2 Jazzy + Zenoh (`rmw_zenoh_cpp`: ~44.0 µs p50, ~75.9 µs p90, ~149.0 µs p99).
> - **lwrcl + FastDDS** (~10.5 µs p50, ~34.3 µs p90, ~104.3 µs p99) beats ROS 2 Jazzy + FastDDS (~45.0 µs p50, ~79.3 µs p90, ~178.3 µs p99) at every percentile.
> - **lwrcl + CycloneDDS** (~16.5 µs p50, ~31.5 µs p90, ~74.3 µs p99) beats ROS 2 Jazzy + CycloneDDS (~37.1 µs p50, ~62.8 µs p90, ~114.7 µs p99) at every percentile.
> - **lwrcl + Adaptive AUTOSAR (iceoryx)** reaches ~43.8 µs p50 / ~164.8 µs p99; its run-to-run spread on this host is large (single-run p50 between ~14 and ~48 µs).
>
> In an interleaved before/after comparison of this release's changes (6 alternating runs each), lwrcl + Zenoh p50 dropped from ~13.8 µs to ~9.0 µs and p90 from ~29.7 µs to ~20.5 µs (zero-copy payload decoding, hand-encoded attachments, no per-sample clock/attachment work when nothing polls). For the DDS backends the differences stayed within run-to-run noise.

**Raw CycloneDDS transport layer** (measured with `ddsperf -L -D 5 ping pong`, CycloneDDS v11.1.0 + iceoryx, bypasses lwrcl callback layer):

| Message size | p50 | p90 | p99 | Min |
|-------------|----:|----:|----:|----:|
| 12 bytes (KS) | 5.2 µs | 8.4 µs | 15.2 µs | 3.3 µs |
| 32 bytes (K32) | 2.3 µs | 4.2 µs | 5.8 µs | 1.9 µs |
| 256 bytes (K256) | 2.5 µs | 7.8 µs | 17.3 µs | 2.1 µs |

### 4. Throughput (Raw CycloneDDS Transport Layer)

Measured with `ddsperf -L -D 5 pub sub` (CycloneDDS v11.1.0, Release build).

| Message size | Messages/sec | Bandwidth |
|-------------|-------------:|----------:|
| 12 bytes (KS) | ~2.20 million/s | ~211 Mb/s |
| 32 bytes (K32) | ~2.58 million/s | ~661 Mb/s |
| 256 bytes (K256) | ~2.38 million/s | **~4.88 Gb/s** |

### 5. Build Time

Clean `lwrcl` library build from source (Debug, parallel `$(nproc)` jobs):

| Backend | Total (i7-14700K, 28 threads) |
|---------|------:|
| CycloneDDS | ~7.8 s |
| FastDDS | ~8.4 s |
| Zenoh | **~7.6 s** |

> Building the entire lwrcl library takes under 10 seconds on a modern machine.

### 6. Source Code Size

Total lines of C/C++ source code (`.cpp` + `.hpp` + `.c` + `.h`) per backend (including ~2,830 lines in shared `common/`):

| Backend | Backend-specific | Total (with `common/`) |
|---------|-----------------:|-----------------------:|
| CycloneDDS | ~3,500 | ~6,330 |
| FastDDS | ~5,290 | ~8,120 |
| vsomeip | ~2,970 | ~5,800 |
| Zenoh | ~3,930 | ~6,760 |
| Adaptive AUTOSAR | ~3,400 | ~6,230 |
| RTI Connext DDS | ~3,420 | ~6,250 |

The entire codebase is small enough to audit manually in an afternoon.

---

### Reproducing the Benchmarks

**Latency benchmark (lwrcl + ROS 2):**
```bash
./benchmarks/latency/build_lwrcl.sh
./benchmarks/latency/build_ros2.sh
./benchmarks/latency/run_all.sh 10
```

**Raw DDS latency (ddsperf):**
```bash
LD_LIBRARY_PATH=/opt/iceoryx/lib:/opt/cyclonedds/lib \
  ddsperf -L -D 5 ping pong
```

**Raw DDS throughput (ddsperf):**
```bash
LD_LIBRARY_PATH=/opt/iceoryx/lib:/opt/cyclonedds/lib \
  ddsperf -L -D 5 -T K256 pub sub
```

**Memory footprint:**
```bash
LD_LIBRARY_PATH=/opt/fast-dds/lib:/opt/fast-dds-libs/lib \
  ./benchmarks/latency/bin/lat_lwrcl_fastdds &
grep -E "VmRSS|VmSize" /proc/$!/status
```

---

## Comparison with ROS 2 Jazzy

All measurements were taken on the same machine (Intel Core i7-14700K, 28 threads, x86\_64, Ubuntu 24.04.5 LTS).
Latency was measured with a C++ ping-pong pair (publisher + subscriber in one process),
`std_msgs::msg::String`, 10 000 samples, 2 000 warm-up, numbers are **round-trip ÷ 2** (one-way).
Each value is the **mean of the middle 5 out of 10 independent runs**.

### Middleware Layer Size

| Component | lwrcl + CycloneDDS | lwrcl + FastDDS | lwrcl + Zenoh | lwrcl + Adaptive AUTOSAR | ROS 2 Jazzy + CycloneDDS | ROS 2 Jazzy + FastDDS | ROS 2 Jazzy + Zenoh |
|-----------|-------------------:|----------------:|--------------:|------------------------:|------------------------:|---------------------:|--------------------:|
| Wrapper / rclcpp layer (`stripped`) | 256 KB | 268 KB | 248 KB | **236 KB** | 2.53 MB | 2.53 MB | 2.98 MB\* |
| Transport / DDS runtime (`stripped`) | **2.84 MB** | 12.88 MB | 14.41 MB | — | **2.84 MB** | 12.88 MB | 14.41 MB |
| **Total** | **~3.1 MB** | ~13.1 MB | ~14.7 MB | — | ~5.4 MB | ~15.4 MB | ~17.4 MB |

\* Includes `librclcpp.so` (2.53 MB) + `librmw_zenoh_cpp.so` (449 KB).

### End-to-End Latency (same-host, same-process, C++ callback API, P-core pinned)

| Metric | lwrcl + CycloneDDS | lwrcl + FastDDS | lwrcl + Zenoh | lwrcl + Adaptive AUTOSAR (iceoryx) | ROS 2 Jazzy + CycloneDDS | ROS 2 Jazzy + FastDDS | ROS 2 Jazzy + Zenoh |
|--------|-------------------:|----------------:|--------------:|-----------------------------------:|------------------------:|---------------------:|--------------------:|
| p50    | ~16.5 µs           | ~10.5 µs        | **~9.6 µs**   | ~43.8 µs                           | ~37.1 µs                | ~45.0 µs             | ~44.0 µs            |
| p90    | ~31.5 µs           | ~34.3 µs        | **~19.6 µs**  | ~81.3 µs                           | ~62.8 µs                | ~79.3 µs             | ~75.9 µs            |
| p99    | ~74.3 µs           | ~104.3 µs       | **~44.4 µs**  | ~164.8 µs                          | ~114.7 µs               | ~178.3 µs            | ~149.0 µs           |
| Min    | ~2.1 µs            | ~3.5 µs         | **~1.2 µs**   | ~6.6 µs                            | ~4.7 µs                 | ~6.0 µs              | ~6.1 µs             |

> lwrcl uses a unified Node-level WaitSet: all subscription `ReadCondition`s are aggregated
> so `Node::spin()` blocks on a single WaitSet and wakes exactly once per delivery.
> Callbacks fire directly in the spin thread (no executor channel hop).
> A per-node mutex serializes concurrent callbacks, providing single-threaded semantics.

### Summary

| Metric | lwrcl + CycloneDDS | lwrcl + FastDDS | lwrcl + Zenoh | lwrcl + Adaptive AUTOSAR (iceoryx) | ROS 2 Jazzy + CycloneDDS | ROS 2 Jazzy + FastDDS | ROS 2 Jazzy + Zenoh |
|--------|:------------------:|:---------------:|:-------------:|:----------------------------------:|:-----------------:|:--------------:|:--------------:|
| Middleware size | **~3.1 MB** ✅ | ~13.1 MB | ~14.7 MB | — | ~5.4 MB | ~15.4 MB | ~17.4 MB |
| Latency p50 | ~16.5 µs | ~10.5 µs | **~9.6 µs** ✅ | ~43.8 µs | ~37.1 µs | ~45.0 µs | ~44.0 µs |
| Latency p90 | ~31.5 µs | ~34.3 µs | **~19.6 µs** ✅ | ~81.3 µs | ~62.8 µs | ~79.3 µs | ~75.9 µs |
| Latency p99 | ~74.3 µs | ~104.3 µs | **~44.4 µs** ✅ | ~164.8 µs | ~114.7 µs | ~178.3 µs | ~149.0 µs |
| Portability | **QNX / Adaptive AUTOSAR** ✅ | **QNX** ✅ | **Linux / macOS / QNX** ✅ | **Adaptive AUTOSAR** ✅ | Linux only | Linux only | Linux only |
| No ROS 2 install | **Yes** ✅ | **Yes** ✅ | **Yes** ✅ | **Yes** ✅ | No | No | No |

---

## Dependencies

- CMake 3.16.3 or later
- C++17-compatible compiler
- Communication backend (CycloneDDS, FastDDS, RTI Connext DDS, vsomeip, or Adaptive AUTOSAR)
- yaml-cpp (included as a submodule)
- Boost (required for vsomeip backend)
- macOS uses Homebrew. For compatibility, `install_cmake_macos.sh` installs/pins CMake 3.31.6 and `install_boost_macos.sh` installs Boost 1.85.

---

## Build Instructions (Linux)

All build scripts follow this pattern:

```
./build_<target>.sh <fastdds|cyclonedds|rtidds|vsomeip|adaptive-autosar> [install|clean]
```

- 1st argument: Communication backend (`fastdds`, `cyclonedds`, `rtidds`, `vsomeip`, or `adaptive-autosar`)
- 2nd argument: `install` to build & install, `clean` to remove build directory

### Prerequisites

- Linux (Ubuntu 22.04 / 24.04 recommended)

> **Note**: If ROS 2 is installed, comment out `source /opt/ros/*/setup.bash` in your `~/.bashrc`. lwrcl does not depend on ROS 2, but having ROS 2 environment variables set may cause build conflicts.

### 1. Clone the Repository

```bash
git clone --recursive <REPOSITORY_URL>
cd lwrcl
```

### 2. Install Communication Backend

Install the backend you want to use. You may install multiple backends without issues.

**CycloneDDS:**

```bash
./scripts/install_cyclonedds.sh
source ~/.bashrc
```

**FastDDS (Ubuntu/Debian):**

```bash
./scripts/install_fast_dds.sh
source ~/.bashrc
```

> For Arch Linux, use `install_fast_dds_archlinux.sh` instead.

**RTI Connext DDS:**

Install RTI Connext DDS separately, ensure that its license enables the
Connext Professional runtime, and source the environment for the target
architecture before configuring or running lwrcl:

```bash
source "$HOME/rti_connext_dds-7.3.0/resource/scripts/rtisetenv_x64Linux4gcc7.3.0.bash"
export RTI_LICENSE_FILE=/path/to/production/rti_license.dat
./build_all.sh rtidds install
```

The `rtidds` build installs lwrcl, generated ROS type libraries, and
`yaml-cpp` under `/opt/rtidds-libs`. The RTI SDK itself is not redistributed.

**vsomeip (SOME/IP):**

```bash
./scripts/install_vsomeip.sh
```

> vsomeip requires Boost and CycloneDDS (for the `idlc` code generator at build time only). Install CycloneDDS first, then run `install_vsomeip.sh`. The vsomeip backend does **not** depend on a DDS runtime — it uses CDR serialization extracted from cyclonedds-cxx as a standalone static library.

**Zenoh (`rmw_zenoh_cpp` compatible):**

```bash
./scripts/install_zenoh.sh
./build_all.sh zenoh install
```

> Requires Rust (`cargo`/`rustc`) and CycloneDDS `idlc` at build time. The Zenoh backend uses `zenoh-cpp` / `zenoh-c` + standalone `lwrcl_cdr` without depending on a DDS runtime, and implements ROS 2 Jazzy `rmw_zenoh_cpp` compatible key expressions (`<domain_id>/<topic>/<type>/<RIHS01_hash>`), `@ros2_lv` liveliness tokens, and `AttachmentData`. Configure router connection via `ZENOH_ROUTER=tcp/127.0.0.1:7447` or `ZENOH_SESSION_CONFIG_URI` if needed.
>
> - **Type hashes are computed at runtime.** `RIHS01` hashes come from the XTypes type information that `idlc` embeds in every generated type, so user-defined messages and services (custom IDL, or `.msg` converted as in `apps/ros_msg_example`) get the same hash ROS 2 computes. No hash table needs to be maintained. If a type has no type information, a zero hash is used with a warning (lwrcl peers still interoperate); `lwrcl::zenoh_compat::register_type_hash()` can supply one manually. After updating, re-run `scripts/install_zenoh.sh` (or `install_zenoh_android.sh`) once so the installed `TopicTraits` exposes the type information.
> - **One Zenoh session per process**, shared by all nodes (as in `rmw_zenoh_cpp`).
> - **QoS:** `TRANSIENT_LOCAL` uses Zenoh's advanced publisher cache / advanced subscriber history (late joiners receive the last `depth` samples). This requires `timestamping` to be enabled; it is enabled by default unless `ZENOH_SESSION_CONFIG_URI` points to your own config. Only `RELIABLE` + `KEEP_ALL` publishers block under congestion; other publishers drop, as in `rmw_zenoh_cpp`.
> - Service callbacks run on a per-service worker thread (serialized with the node's other callbacks), not on the Zenoh network thread.

**Adaptive AUTOSAR (ara::com):**

- Install Adaptive AUTOSAR runtime to `/opt/autosar-ap` (for example with [`Adaptive-AUTOSAR`](https://github.com/tatsuyai713/Adaptive-AUTOSAR)).
- CycloneDDS is still required as the DDS runtime backend used by `ara::com`.
- Build with `adaptive-autosar` backend (see below).

### 3. Build Support Libraries

```bash
./build_libraries.sh fastdds install
```

### 4. Build ROS Data Types

Builds ROS 2 compatible message types (`std_msgs`, `sensor_msgs`, `geometry_msgs`, etc.).

```bash
./build_data_types.sh fastdds install
```

### 5. Build lwrcl

```bash
./build_lwrcl.sh fastdds install
```

### 6. Build Sample Applications (Optional)

```bash
./build_apps.sh fastdds install
```

Built binaries are placed in `apps/install-fastdds/`.

> **To use CycloneDDS, replace `fastdds` with `cyclonedds` in the commands above.**
> **To use RTI Connext DDS, source its `rtisetenv` script and replace `fastdds` with `rtidds`.**
> **To use vsomeip, replace `fastdds` with `vsomeip` in the commands above.**
> **For Adaptive AUTOSAR, run the backend-specific steps below.**

## Build Instructions (macOS / Homebrew)

On macOS, install build tools with Homebrew. DDS runtimes and lwrcl are still installed under the same `/opt` prefixes used on Linux. The scripts auto-detect both Apple Silicon and Intel Homebrew prefixes.

```bash
brew install git openssl@3 automake autoconf libtool bison flex
./scripts/install_boost_macos.sh
./scripts/install_cmake_macos.sh
```

`install_boost_macos.sh` installs Boost 1.85 from a local Homebrew tap for vsomeip compatibility. `install_cmake_macos.sh` downgrades Homebrew CMake to 3.31.6 and pins it, avoiding CMake 4 policy errors in older Fast-DDS dependencies.

Recommended CycloneDDS flow:

```bash
./scripts/install_cyclonedds.sh
./build_all.sh cyclonedds install
```

Install prefixes:

| Backend | DDS runtime | lwrcl / data types |
|---------|-------------|--------------------|
| CycloneDDS | `/opt/cyclonedds` | `/opt/cyclonedds-libs` |
| FastDDS | `/opt/fast-dds` | `/opt/fast-dds-libs` |
| vsomeip | `/opt/vsomeip` | `/opt/vsomeip-libs` |

FastDDS flow:

```bash
./scripts/install_fast_dds.sh
./scripts/install_fast_dds_gen.sh
./build_all.sh fastdds install
```

vsomeip flow:

```bash
./scripts/install_cyclonedds.sh
./scripts/install_vsomeip.sh
./build_all.sh vsomeip install
```

If the dynamic loader cannot find installed dylibs at runtime, set the backend-specific library path, for example:

```bash
export DYLD_LIBRARY_PATH=/opt/iceoryx/lib:/opt/cyclonedds/lib:/opt/cyclonedds-libs/lib:${DYLD_LIBRARY_PATH:-}
```

iceoryx shared-memory transport is enabled by default on macOS as well. `install_cyclonedds.sh` detects `/opt/iceoryx`; if it is missing, it runs `install_iceoryx.sh` first and then builds CycloneDDS with `ENABLE_SHM=ON`. Use `./scripts/install_cyclonedds.sh --disable-shm` or `--skip-iceoryx` only when you explicitly want a UDP-only CycloneDDS build.

### Adaptive AUTOSAR Build Flow

Adaptive AUTOSAR backend uses `ara::com` APIs. It still requires `yaml-cpp`, so run `build_libraries.sh adaptive-autosar install` first.

```bash
./build_libraries.sh adaptive-autosar install
./build_data_types.sh adaptive-autosar install
./build_lwrcl.sh adaptive-autosar install
./build_apps.sh adaptive-autosar install
```

Built sample binaries are placed in `apps/install-adaptive-autosar/`.

Adaptive AUTOSAR backend is now ARXML-mediated:

- App build-time (`build_apps.sh adaptive-autosar`) auto-generates mapping/manifest by scanning app source calls (`create_publisher`, `create_subscription`, `create_service`, `create_client`) via `autosar-generate-comm-manifest` (installed from Adaptive-AUTOSAR into `PATH`).
- App build-time also generates a proxy/skeleton header from mapping via `autosar-generate-proxy-skeleton` (installed from Adaptive-AUTOSAR into `PATH`).
- Generated manifest includes both `msg` topics and `srv` request/response topics.
- Generated artifacts are installed to:
  - `/opt/autosar-ap-libs/share/lwrcl/autosar/lwrcl_autosar_manifest.arxml`
  - `/opt/autosar-ap-libs/share/lwrcl/autosar/lwrcl_autosar_topic_mapping.yaml`
  - `/opt/autosar-ap-libs/share/lwrcl/autosar/lwrcl_autosar_manifest.yaml`
  - `/opt/autosar-ap-libs/share/lwrcl/autosar/lwrcl_autosar_manifest_dds.yaml`
  - `/opt/autosar-ap-libs/share/lwrcl/autosar/lwrcl_autosar_manifest_iceoryx.yaml` (when codegen supports `event_binding: iceoryx`)
  - `/opt/autosar-ap-libs/share/lwrcl/autosar/lwrcl_autosar_manifest_vsomeip.yaml`
- Generated app-local proxy/skeleton header:
  - `apps/build-adaptive-autosar/autosar/generated/lwrcl_autosar_proxy_skeleton.hpp`
- Runtime `adaptive-autosar` Publisher/Subscription use generated `ara::com` Proxy/Skeleton classes, and transport selection is driven by `ARA_COM_EVENT_BINDING` (preferred). `ARA_COM_BINDING_MANIFEST` remains available as a fallback.

Required Adaptive-AUTOSAR codegen commands:

- `autosar-generate-comm-manifest`
- `autosar-generate-proxy-skeleton`
- Default install location: `/opt/autosar-ap/bin` (added to `PATH` by Adaptive AUTOSAR build scripts)
- Script source location in Adaptive-AUTOSAR project: `tools/ara_com_codegen/`
- If `autosar-generate-comm-manifest --help` does not list `iceoryx` in `--event-binding`, update Adaptive-AUTOSAR codegen tools or override `AUTOSAR_COMM_MANIFEST_GENERATOR`.

Adaptive AUTOSAR mapping-related environment variables:

| Variable | Purpose |
|----------|---------|
| `ARA_COM_TOPIC_MAPPING` | Runtime path override for topic mapping YAML |
| `ARA_COM_REQUIRE_TOPIC_MAPPING=1` | Fail when topic is not found in mapping |
| `ARA_COM_DISABLE_TOPIC_MAPPING=1` | Disable mapping and use direct DDS topic names |
| `ARA_COM_EVENT_BINDING` | Runtime transport selection (`dds`, `iceoryx`, `vsomeip`, `auto`) |
| `ARA_COM_BINDING_MANIFEST` | Runtime fallback manifest path when `ARA_COM_EVENT_BINDING` is unset |
| `AUTOSAR_APP_SOURCE_ROOT` | App source root to scan for topic/service usage |
| `AUTOSAR_ARXML_GENERATOR` | Build-time override for ARXML generator script path |
| `AUTOSAR_COMM_MANIFEST_GENERATOR` | Build-time override for mapping generator command (default: `autosar-generate-comm-manifest`) |
| `AUTOSAR_PROXY_SKELETON_GENERATOR` | Build-time override for proxy/skeleton generator command (default: `autosar-generate-proxy-skeleton`) |
| `AUTOSAR_PROXY_SKELETON_PATCHER` | Build-time override for generated proxy/skeleton post-patcher script (default: `scripts/patch_autosar_proxy_skeleton_runtime_name.py`) |
| `AUTOSAR_EVENT_BINDING` | Build-time default `event_binding` for `lwrcl_autosar_manifest.yaml` (default: `auto`) |
| `AUTOSAR_GENERATE_BINDING_PROFILES=1` | Also generate/install `lwrcl_autosar_manifest_dds.yaml`, `lwrcl_autosar_manifest_iceoryx.yaml`, and `lwrcl_autosar_manifest_vsomeip.yaml` |
| `ARA_COM_ICEORYX_RUNTIME_NAME` | Runtime fixed iceoryx app name override (if unset, lwrcl appends PID to avoid collisions) |
| `ARA_COM_ICEORYX_RUNTIME_PREFIX` | Runtime prefix for auto-generated iceoryx app name (`<prefix>_<pid>`) |
| `VSOMEIP_PREFIX` | Build-time vsomeip install prefix override (default: `/opt/vsomeip`) |
| `VSOMEIP_CONFIGURATION` | Runtime vsomeip configuration file path |

Adaptive AUTOSAR runtime transport switch (same app binary, no app code change):

```bash
# CycloneDDS transport profile
# (current Adaptive-AUTOSAR reference runtime requires routing manager process)
unset ARA_COM_BINDING_MANIFEST
export ARA_COM_EVENT_BINDING=dds
export VSOMEIP_CONFIGURATION=/opt/autosar-ap/configuration/vsomeip-rpi.json
/opt/autosar-ap/bin/autosar_vsomeip_routing_manager &
apps/install-adaptive-autosar/bin/example_class_sub &
apps/install-adaptive-autosar/bin/example_class_pub

# iceoryx transport profile
unset ARA_COM_BINDING_MANIFEST
export ARA_COM_EVENT_BINDING=iceoryx
iox-roudi &
apps/install-adaptive-autosar/bin/example_class_sub &
apps/install-adaptive-autosar/bin/example_class_pub

# SOME/IP transport profile
unset ARA_COM_BINDING_MANIFEST
export ARA_COM_EVENT_BINDING=vsomeip
export VSOMEIP_CONFIGURATION=/opt/autosar-ap/configuration/vsomeip-rpi.json
/opt/autosar-ap/bin/autosar_vsomeip_routing_manager &
apps/install-adaptive-autosar/bin/example_class_sub &
apps/install-adaptive-autosar/bin/example_class_pub
```

If both variables are set, `ARA_COM_EVENT_BINDING` takes precedence over `ARA_COM_BINDING_MANIFEST`.

Switch verification checklist:

- DDS profile: subscriber prints `I heard: 'Hello, world! ...'`, and routing manager log does not show `REGISTER EVENT`.
- iceoryx profile: subscriber prints `I heard: 'Hello, world! ...'` with `iox-roudi` running and no runtime transport errors.
- SOME/IP profile: subscriber prints `I heard: 'Hello, world! ...'`, and routing manager log shows `REGISTER EVENT` / `SUBSCRIBE`.

Adaptive AUTOSAR transport acceleration:

- User code uses the same `Publisher<T>::publish(const T&)` and subscription callback API.
- With `ARA_COM_EVENT_BINDING=iceoryx` and `iox-roudi` running, trivially-copyable message types can use the iceoryx-backed path internally. Non-trivial ROS message types safely fall back to typed `Send(const T&)`.
- `example_zero_copy_pub` / `example_zero_copy_sub` are built for `adaptive-autosar` as normal publish/subscribe examples.

### Cleaning Build Directories

```bash
./build_lwrcl.sh fastdds clean
```

> Build directories are separated by backend (`build-fastdds` / `build-cyclonedds` / `build-vsomeip` / `build-adaptive-autosar`). Switching backends does not require cleaning.

### Installation Paths

| Backend | DDS Install Path | lwrcl Install Path |
|---------|-----------------|-------------------|
| FastDDS | `/opt/fast-dds` | `/opt/fast-dds-libs` |
| CycloneDDS | `/opt/cyclonedds` | `/opt/cyclonedds-libs` |
| vsomeip | `/opt/vsomeip` | `/opt/vsomeip-libs` |
| Adaptive AUTOSAR | `/opt/autosar-ap` | `/opt/autosar-ap-libs` (includes `yaml-cpp` via `build_libraries.sh adaptive-autosar`) |

---

## CycloneDDS Zero-Copy (iceoryx)

For CycloneDDS backend, lwrcl uses native writer-loan/read-loan APIs when available and falls back safely when loaning is unavailable. To strictly verify native loaning, use fixed-size message types such as `fixedsized_msgs`; regular ROS messages with variable-length sequences may fall back.

To enable SHM zero-copy transport with iceoryx, simply run:

```bash
./scripts/install_cyclonedds.sh
```

`install_cyclonedds.sh` automatically detects whether iceoryx is present. If not found, it installs iceoryx to `/opt/iceoryx` (including the container-safe ACL fallback) before building CycloneDDS with `ENABLE_SHM=ON`.

To opt out of automatic iceoryx installation and build without SHM:

```bash
./scripts/install_cyclonedds.sh --skip-iceoryx
# or
./scripts/install_cyclonedds.sh --disable-shm
```

The lwrcl install step also installs the default runtime profiles:

- Fast DDS: `/opt/fast-dds-libs/etc/fastdds.xml`
- CycloneDDS: `/opt/cyclonedds-libs/etc/cyclonedds-lwrcl.xml`

lwrcl loads these profiles automatically when the corresponding environment variable is not already set. Fast DDS keeps both SHM and UDP enabled, so same-host peers can use SHM/DataSharing and non-local peers can fall back to UDP without changing the ROS 2-style API.

For CycloneDDS SHM, start `iox-roudi` before running:

```bash
export LD_LIBRARY_PATH=/opt/iceoryx/lib:/opt/cyclonedds/lib:/opt/cyclonedds-libs/lib:${LD_LIBRARY_PATH}
export DYLD_LIBRARY_PATH=/opt/iceoryx/lib:/opt/cyclonedds/lib:/opt/cyclonedds-libs/lib:${DYLD_LIBRARY_PATH:-}
iox-roudi
```

You can still override the auto-loaded profile explicitly:

```bash
export CYCLONEDDS_URI=file:///opt/cyclonedds-libs/etc/cyclonedds-lwrcl.xml
export FASTDDS_DEFAULT_PROFILES_FILE=/opt/fast-dds-libs/etc/fastdds.xml
```

If you need strict ACL enforcement (instead of the default container-safe fallback), reinstall iceoryx separately:

```bash
./scripts/install_iceoryx.sh --force --strict-acl
./scripts/install_cyclonedds.sh --skip-iceoryx --enable-shm
```

Container-side setting (preferred if host supports tmpfs ACL):

```bash
docker run ... \
  --tmpfs /dev/shm:rw,nosuid,nodev,noexec,size=4g,mode=1777,acl \
  <image>
```

```yaml
services:
  app:
    tmpfs:
      - /dev/shm:rw,nosuid,nodev,noexec,size=4g,mode=1777,acl
```

If the host kernel/filesystem does not support tmpfs POSIX ACL, container settings alone cannot enable ACL.

Use the backend test runners to verify the accelerated transport path. `test_shm_zero_copy` uses the normal ROS 2-style `Publisher::publish(const T&)` and subscription callback API with `fixedsized_msgs::msg::FixedImageVgaMono8`; application code does not need to switch to a backend-specific message type or loaned-message API. The test also checks the active backend profile so a UDP-only or localhost-only configuration does not pass as a zero-copy/SHM setup.

```bash
./test/run_tests_fastdds.sh all
./test/run_tests_cyclonedds.sh all
```

SHM/DataSharing is configured as the default transport fast path and the tests use the normal publish/subscribe API.

---

## Tests

Backend-specific gtest suites are available under `test/`.

```bash
./test/run_tests_fastdds.sh all
./test/run_tests_cyclonedds.sh all
./test/run_tests_vsomeip.sh all
```

Local smoke tests can be run for a selected backend.

```bash
./run_smoke_local.sh --backend cyclonedds
./run_smoke_local.sh --backend fastdds
./run_smoke_local.sh --backend vsomeip
```

Use `--no-build` to validate already-built artifacts only.

```bash
./run_smoke_local.sh --backend cyclonedds --no-build
```

---

## QNX 8.0 Build

Set up QNX SDP environment variables (`QNX_TARGET`, etc.) before building.

```bash
source ~/qnx800/qnxsdp-env.sh
# Optional (default: aarch64le)
export AUTOSAR_QNX_ARCH=aarch64le
```

FastDDS/CycloneDDS backends:

```bash
./build_libraries_qnx.sh <fastdds|cyclonedds> install
./build_data_types_qnx.sh <fastdds|cyclonedds> install
./build_lwrcl_qnx.sh <fastdds|cyclonedds> install
./build_apps_qnx.sh <fastdds|cyclonedds> install
```

Adaptive AUTOSAR backend (`adaptive-autosar`):

```bash
# 1) Build QNX middleware + Adaptive AUTOSAR runtime (Adaptive-AUTOSAR repository)
cd ../Adaptive-AUTOSAR
./qnx/scripts/build_libraries_qnx.sh all install
./qnx/scripts/build_autosar_ap_qnx.sh install

# 2) Build lwrcl with adaptive-autosar backend
cd ../lwrcl-unified
./build_libraries_qnx.sh adaptive-autosar install
./build_data_types_qnx.sh adaptive-autosar install
./build_lwrcl_qnx.sh adaptive-autosar install
./build_apps_qnx.sh adaptive-autosar install
```

QNX default installation paths:

| Backend | Runtime/Middleware | lwrcl |
|---------|--------------------|-------|
| FastDDS | `/opt/qnx/fast-dds` | `/opt/qnx/fast-dds-libs` |
| CycloneDDS | `/opt/qnx/cyclonedds` (+ iceoryx: `/opt/qnx/iceoryx`) | `/opt/qnx/cyclonedds-libs` |
| Adaptive AUTOSAR | Adaptive AUTOSAR: `/opt/qnx/autosar-ap/aarch64le`, CycloneDDS: `/opt/qnx/cyclonedds` | `/opt/qnx/autosar-ap-libs` (includes `yaml-cpp` via `build_libraries_qnx.sh adaptive-autosar`) |

---

## Repository Structure

```
lwrcl/
├── lwrcl/                      # Core library
│   ├── fastdds/               # FastDDS implementation
│   │   ├── lwrcl/            # lwrcl core
│   │   ├── tf2/              # Coordinate transforms
│   │   ├── tf2_ros/          # tf2 ROS integration
│   │   └── lwrcl_ffi/        # Dart/Flutter FFI
│   ├── cyclonedds/            # CycloneDDS implementation
│   │   ├── lwrcl/
│   │   ├── tf2/
│   │   └── tf2_ros/
│   ├── adaptive-autosar/       # Adaptive AUTOSAR (ara::com) implementation
│   │   ├── lwrcl/
│   │   ├── tf2/
│   │   └── tf2_ros/
│   └── vsomeip/               # vsomeip (SOME/IP) implementation
│       └── lwrcl/
├── data_types/                 # ROS 2 compatible message types
│   └── src/
│       ├── ros-data-types-for-fastdds/    # FastDDS (submodule)
│       └── ros-data-types-cyclonedds/     # CycloneDDS (submodule)
├── libraries/                  # Support libraries
│   └── src/
│       ├── yaml-cpp/          # YAML parser (submodule)
│       └── domain_participant_counter/
├── apps/                       # Sample applications
├── scripts/                    # DDS install & utility scripts
│   └── ...                     # Adaptive AUTOSAR codegen tools are provided by Adaptive-AUTOSAR project
├── packages/
│   └── lwrcl_dart/            # Dart/Flutter FFI bindings
├── build_libraries.sh
├── build_data_types.sh
├── build_lwrcl.sh
└── build_apps.sh
```

---

## Sample Applications

The following samples are available in `apps/lwrcl_example/`:

| Sample | Description |
|--------|-------------|
| `example_class_pub` | Class-based Publisher |
| `example_class_sub` | Class-based Subscriber |
| `example_class_pubsub_executor` | Pub/Sub with Executor |
| `example_namespace` | Namespace usage |
| `example_qos_presets` | QoS presets |
| `example_service_server` | Service server |
| `example_service_client` | Service client |
| `example_timer` | Timer usage |
| `example_timer_control` | Timer control |
| `example_sim_clock_pub` | Publishes simulation time on `/clock` |
| `example_sim_time` | Timer driven by simulation time (`use_sim_time`) |
| `example_spin` | spin / spin_some usage |
| `example_waitset` | WaitSet usage |
| `example_zero_copy_pub` | Zero Copy Publisher |
| `example_zero_copy_sub` | Zero Copy Subscriber |

Additional samples for image transport and custom message types are available under `apps/`.

---

## API Usage

lwrcl exposes its API under the `rclcpp` namespace. Below are basic usage examples.

### Initialization and Node Creation

```cpp
#include "rclcpp/rclcpp.hpp"

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("my_node");

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
```

### Publisher / Subscriber

```cpp
// Publisher
auto pub = node->create_publisher<std_msgs::msg::String>("topic", 10);
auto msg = std::make_shared<std_msgs::msg::String>();
msg->data() = "Hello";
pub->publish(msg);

// Subscriber
auto sub = node->create_subscription<std_msgs::msg::String>(
    "topic", 10,
    [](const std_msgs::msg::String& msg) {
        std::cout << msg.data() << std::endl;
    }
);
```

### Service / Client

```cpp
// Service
auto service = node->create_service<example_interfaces::srv::AddTwoInts>(
    "add_two_ints",
    [](std::shared_ptr<example_interfaces::srv::AddTwoInts::Request> req,
       std::shared_ptr<example_interfaces::srv::AddTwoInts::Response> res) {
        res->sum() = req->a() + req->b();
    }
);

// Client
auto client = node->create_client<example_interfaces::srv::AddTwoInts>("add_two_ints");
```

### Timer

```cpp
auto timer = node->create_wall_timer(
    std::chrono::seconds(1),
    []() { std::cout << "tick" << std::endl; }
);
```

### Simulation Time (use_sim_time)

As in ROS 2, a node follows simulation time when its `use_sim_time` parameter is `true`. Its clock (`node->now()`, `node->get_clock()`) then reads the `rosgraph_msgs/msg/Clock` messages published on `/clock` by Gazebo, `ros2 bag play --clock` or any other clock source; it reads 0 until the first message arrives. All backends support it.

```bash
./my_node --ros-args -p use_sim_time:=true      # command line
```

```cpp
// In code (before or after the node starts)
auto node = rclcpp::Node::make_shared("my_node",
    rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("use_sim_time", true)}));
node->set_parameter(rclcpp::Parameter("use_sim_time", false));   // back to system time
```

`use_sim_time` can also be set in a `--params-file`. Under simulation time:

- `create_timer()` timers and `rclcpp::Rate(hz, node->get_clock())` follow `/clock`. They speed up or slow down with the simulation and stop while it is paused. `create_wall_timer()` and `WallRate` keep using the steady clock.
- `/clock` is received on a dedicated thread (like rclcpp's clock thread), so the clock keeps advancing while the node is blocked in `rate.sleep()` or is not being spun.
- With the Adaptive AUTOSAR backend, `/clock` must be present in the generated topic mapping (the `lwrcl_example` sample apps reference it).

`example_sim_clock_pub` and `example_sim_time` in `apps/lwrcl_example` show both sides:

```bash
./example_sim_clock_pub 10 &                           # /clock at 10x real time
./example_sim_time --ros-args -p use_sim_time:=true    # 1 s timer fires every 100 ms
```

### QoS Configuration

```cpp
// Using a preset
auto pub = node->create_publisher<std_msgs::msg::String>("topic", rclcpp::SensorDataQoS());

// Custom QoS
rclcpp::QoS qos(10);
qos.reliability(rclcpp::QoS::ReliabilityPolicy::RELIABLE);
qos.durability(rclcpp::QoS::DurabilityPolicy::TRANSIENT_LOCAL);
auto pub2 = node->create_publisher<std_msgs::msg::String>("topic", qos);
```

### Parameter

```cpp
node->declare_parameter("my_param", 42);
int value;
node->get_parameter("my_param", value);
```

### Logging

```cpp
auto logger = node->get_logger();
RCLCPP_INFO(logger, "Hello %s", "world");
RCLCPP_WARN(logger, "Warning message");
RCLCPP_ERROR(logger, "Error: %d", error_code);
```

### Executor

```cpp
rclcpp::executors::MultiThreadedExecutor executor;
executor.add_node(node);
executor.spin();
```

---

## Android (C++ / NDK)

lwrcl can be cross-compiled with the Android NDK for the **zenoh** and **Fast DDS** backends and used from C++.
Everything is installed under `/opt/android/<backend>/<ABI>` (override with `ANDROID_ROOT` or `ANDROID_PREFIX`).

```bash
# NDK: auto-detected (ANDROID_HOME, ~/Android/Sdk, ~/*/android-sdk, ...), or set ANDROID_NDK_HOME
# ABI: arm64-v8a (default) or x86_64 (emulator) - as an argument or --abi <abi>
# API: --api <level> (default 31)

./build_all_android.sh zenoh            # zenoh-c (Rust) + zenoh-cpp + lwrcl_cdr -> yaml-cpp -> data types -> lwrcl -> examples
./build_all_android.sh fastdds          # Fast DDS -> yaml-cpp -> data types -> lwrcl -> examples
./build_all_android.sh zenoh x86_64     # same for the x86_64 emulator -> /opt/android/zenoh/x86_64
```

The first build asks for sudo once to hand `/opt/android` to your user; later builds need no sudo.

| Backend | Install prefix | Host requirements |
|---------|----------------|-------------------|
| zenoh   | `/opt/android/zenoh/<ABI>`   | NDK, Rust (`rustup` + `cargo`), CycloneDDS `idlc` on the host (`/opt/cyclonedds`, or set `IDLC_PREFIX`) |
| fastdds | `/opt/android/fastdds/<ABI>` | NDK, git, CMake, Fast-DDS-Gen `fastddsgen` on the host (`/opt/fast-dds-gen`, or set `FASTDDS_GEN_PREFIX`) |

The host code generators are installed with `./scripts/install_fast_dds_gen.sh` (fastddsgen) and `./scripts/install_cyclonedds.sh` (idlc). They do not need to be on `PATH`.

Android counterparts of the QNX scripts (all take `<fastdds|zenoh>` and optionally `arm64-v8a|x86_64`):

| QNX | Android |
|-----|---------|
| `scripts/install_fast_dds_qnx.sh` | `scripts/install_fast_dds_android.sh` / `scripts/install_zenoh_android.sh` |
| `build_libraries_qnx.sh` | `build_libraries_android.sh <backend> install` |
| `build_data_types_qnx.sh` | `build_data_types_android.sh <backend> install` |
| `build_lwrcl_qnx.sh` | `build_lwrcl_android.sh <backend> install` |
| `build_apps_qnx.sh` | `build_apps_android.sh <backend> install` |
| `apps/advanced/build_and_run_advanced_qnx.sh` | `apps/advanced/build_and_run_advanced_android.sh <backend> [build\|run\|list\|clean] [target]` |
| `deploy_qnx.sh <executable>` | `deploy_android.sh <backend> deploy <executable>` (adb) |
| — | `build_all_android.sh <backend>` (all of the above in order) |

Two ways to develop in C++:

- **Native executables over adb** — the examples in `apps/lwrcl_example` are built as Android executables:
  ```bash
  ./deploy_android.sh zenoh run example_class_pubsub_executor      # push exe + needed .so, run via adb
  ZENOH_ROUTER=tcp/192.168.1.10:7447 ./deploy_android.sh zenoh run example_class_sub
  ./deploy_android.sh fastdds deploy /opt/android/fastdds/arm64-v8a/bin/example_class_pub
  ./apps/advanced/build_and_run_advanced_android.sh zenoh build
  ./apps/advanced/build_and_run_advanced_android.sh zenoh run state_machine_controller
  ```
  Executables carry a `$ORIGIN`-relative RUNPATH, so they find their libraries without `LD_LIBRARY_PATH`.
- **Android app in pure C++** — `apps/android/LwrclNativeSample` is an Android Studio project (NativeActivity, no Java/Kotlin)
  that links lwrcl from `/opt/android/<backend>/<ABI>`; switch the backend with `lwrcl.backend` in `gradle.properties`.
  See [apps/android/LwrclNativeSample/README.md](apps/android/LwrclNativeSample/README.md).

On Android, `RCLCPP_*` log output is also written to logcat (tag = node name).

---

## Dart / Flutter Integration (Experimental)

Dart FFI bindings are available in `packages/lwrcl_dart/`. The FFI build is disabled by default.

To enable it, set the `BUILD_FFI` environment variable:

```bash
BUILD_FFI=ON ./build_lwrcl.sh fastdds install
```

See `packages/lwrcl_dart/` for details.

---

## Related Projects

- [Fast-DDS](https://github.com/eProsima/Fast-DDS) — DDS implementation by eProsima
- [CycloneDDS](https://github.com/eclipse-cyclonedds/cyclonedds) — DDS implementation by Eclipse
- [vsomeip](https://github.com/COVESA/vsomeip) — SOME/IP implementation by COVESA
- [yaml-cpp](https://github.com/jbeder/yaml-cpp) — YAML parser
- [geometry2](https://github.com/ros2/geometry2) — Original tf2/tf2_ros project

---

## License

Apache License 2.0. See [LICENSE](LICENSE) for details.
