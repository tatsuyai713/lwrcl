# Same-host delivery and runtime footprint

[Final five-run results](results/final-2026-12-31/README.md) · [Same-backend ROS 2 comparisons](results/final-2026-12-31/ratios.csv) · [Prior Cyclone DDS and Zenoh results](results/matched-2026-12-31/README.md) · [Earlier optimized matrix](results/tuning-2026-12-31/summary.md) · [ROS 2 ratios and change history](results/tuning-2026-12-31/README.md) · [Before tuning](results/same-host/summary.md) · [Trial CSV](results/same-host/delivery.csv) · [ELF manifest](results/same-host/footprint.csv)

## Optimized matrix

Use the prerequisites below. The optimized run uses the ALL profile with GCC 12+ on Linux. The optional `LWRCL_COMPACT_RELEASE=ON` flag applies `-Oz -fvisibility-inlines-hidden -flto=4` to the Release runtime. It defaults to OFF. Rebuild consumers after changing the public headers. For the default install locations, run the following in Bash from the repository root with a fresh output directory.

```bash
set -e
bench=./benchmarks/latency
for backend in native cyclonedds fastdds zenoh adaptive-autosar; do
  LWRCL_COMPACT_RELEASE=ON ./build_lwrcl.sh "$backend" install --profile all
  "$bench/build_delivery.sh" "${backend/adaptive-autosar/autosar}"
done
"$bench/build_delivery.sh" native --fixed-ipc
"$bench/build_delivery.sh" cyclonedds --fixed-ipc
"$bench/build_ros2.sh"
source /opt/ros/jazzy/setup.bash
export BENCH_CPUS=0-15 ROS_DOMAIN_ID=42
export ZENOH_CONFIG_OVERRIDE='listen/endpoints=["tcp/127.0.0.1:7447"];scouting/multicast/enabled=false'
bin=${BIN_DIR:-$bench/bin}
args=(--runs 5 --output run-optimized
      --prefix native="$bin:/opt/native-libs/lib"
      --prefix cyclone="$bin:/opt/cyclonedds-libs/lib"
      --prefix fast="$bin:/opt/fast-dds-libs/lib"
      --prefix zenoh="$bin:/opt/zenoh-libs/lib"
      --prefix autosar="$bin:/opt/autosar-ap-libs/lib"
      --prefix ros-c="$bin" --prefix ros-f="$bin" --prefix ros-z="$bin")
python3 "$bench/evaluate_matrix.py" "${args[@]}"
python3 "$bench/evaluate_matrix.py" "${args[@]}" --fixed
```

The matrix rotates the order within matched pairs and checks the mapped wrapper. Ratios use unrounded medians and count a full pass only when all five metrics are at most half the reference with no skipped transmissions or lost messages. Ratios pair Cyclone DDS, Fast DDS and Zenoh with their corresponding ROS 2 RMWs. Native and AUTOSAR have no matching RMW in this matrix and are reported separately without ROS 2 ratios. The fixed-size path has no matching ROS 2 trial. For paired comparisons between two installations see `python3 benchmarks/latency/compare_variants.py --help`.

## Matched runs

[Three-way results for Cyclone DDS and Zenoh](results/matched-2026-12-31/README.md)

Build each revision and its delivery binaries separately using the optimized matrix settings above. Keep each executable with the headers and runtime it was built against. Set `OLD` and `NEW` to the respective staging directories, each containing `bin`, `cyclonedds/lib` and `zenoh/lib`. Put the Jazzy `delivery_ros2` executable in `$OLD/bin`. Use the same CPU list, domain and Zenoh router settings as above.

```bash
source /opt/ros/jazzy/setup.bash
python3 benchmarks/latency/evaluate_matched.py --modes cyclone zenoh --runs 3 \
  --before "cyclone=$OLD/bin:$OLD/cyclonedds/lib" --before "zenoh=$OLD/bin:$OLD/zenoh/lib" \
  --after "cyclone=$NEW/bin:$NEW/cyclonedds/lib" --after "zenoh=$NEW/bin:$NEW/zenoh/lib" \
  --ros "ros-c=$OLD/bin" --ros "ros-z=$OLD/bin" --output run-matched
```

To repeat only the in-process image check, include `--cases local-image` and select a fresh output directory. This produces `trials.csv` and `ratios.csv` for the selected workload.

Each workload rotates through three positions for the baseline, candidate and matching ROS 2 RMW. The trial log records the order. See `ratios.csv` for candidate/baseline and candidate/ROS 2 comparisons. Router-inclusive CPU and PSS are computed by summing each trial before taking the median.

## Reproduce on Linux

Install current Release builds of lwrcl with generated IDL for the selected stacks, yaml-cpp, GNU binutils, Python 3.9+, util-linux and ROS 2 Jazzy with the selected RMWs. The full run needs Zenoh, rmw_zenoh_cpp, the Adaptive AUTOSAR AP with its generated topic manifest and iceoryx RouDi. Run on an isolated host with no other RouDi or Zenoh router listening on TCP 7447. Use a clean environment without application-specific middleware profiles. Run from the repository root with a fresh output directory.

```bash
set -e
bench=./benchmarks/latency
"$bench/build_delivery.sh" cyclonedds
"$bench/build_delivery.sh" fastdds
"$bench/build_delivery.sh" native
"$bench/build_delivery.sh" zenoh
"$bench/build_delivery.sh" autosar
"$bench/build_ros2.sh"
source /opt/ros/jazzy/setup.bash
mkdir run-delivery
ROS_DOMAIN_ID=42 BENCH_CPUS=0-15 "$bench/profile_native.py" \
  --modes cyclone fast native zenoh autosar ros-c ros-f ros-z --runs 5 \
  --output run-delivery/delivery.csv
"$bench/footprint.py" run-delivery/delivery.csv.maps --output run-delivery/footprint.csv
"$bench/report.py" run-delivery > run-delivery/summary.md
```

For a Native-only run, build only native and use `--modes native`. Without ROS, omit the ros-* modes and skip ROS build and setup. To include lwrcl Zenoh alone, supply a compatible router in ZENOH_ROUTER_BIN. Set `BENCH_CPUS` to an allowed CPU list or an empty string to disable affinity. For staged builds set `LWRCL_PREFIX` and `DDS_PREFIX` per build, and set `CYCLONEDDS_LD`, `FASTDDS_LD`, `ZENOH_LD`, `AUTOSAR_LD` and `NATIVE_LD` to the corresponding library search paths at runtime. Keep `BIN_DIR` consistent through footprint collection. Run it before changing installed files. The intermediate `.maps` contains absolute local paths.

### In-process String latency and memory

Use the same executables and environment as above. The focused test runs the eight stacks in a shuffled order within each block, with a fresh process for every trial. The application publishes a 64-byte String at 1 kHz while a second thread spins the executor. Timing includes the wakeup and dispatch of the callback. The producer does not execute the callback itself.

```bash
bench=./benchmarks/latency
mkdir run-string
ROS_DOMAIN_ID=42 BENCH_CPUS=0-15 "$bench/profile_native.py" --local-string \
  --modes cyclone native fast zenoh autosar ros-c ros-f ros-z --runs 5 \
  --output run-string/delivery.csv
"$bench/footprint.py" run-string/delivery.csv.maps --output run-string/footprint.csv
"$bench/report.py" run-string --local-string > run-string/summary.md
```

For a Native-only check use `--modes native`. The application needs no CPU isolation, scheduling priority or busy-wait loop. On an idle system, CPU power management and scheduler wakeups can account for much of the observed latency. Report p99, missed transmit slots and loss alongside the median.

### Fast DDS by LWRCL profile

[Trial CSV](results/same-host/profiles.csv) · [Driver](compare_profiles.py)

The profile comparison repeats the local String workload in five shuffled blocks. Each profile has a separate application and library. The driver checks the installed header and the runtime loaded by each process. The application uses `-O2` throughout. The Release library uses `-Os` in LIGHT and `-O3` in the other profiles. The comparison includes the effect of those compiler options.

Start with a Fast DDS prefix containing the generated message types and yaml-cpp. Build the five profiles, then stage each in an empty directory. Use a fresh output path for each run.

```bash
set -e
bench=./benchmarks/latency
types=$(realpath "${LWRCL_PREFIX:-/opt/fast-dds-libs}")
root=$(mktemp -d)
for level in light basic standard extended all; do
  ./build_lwrcl.sh fastdds --profile "$level"
  build=lwrcl/build-fastdds-$level
  if [ "$level" = all ]; then build=lwrcl/build-fastdds; fi
  prefix="$root/$level"
  cmake --install "$build" --prefix "$prefix"
  for name in builtin_interfaces geometry_msgs rcl_interfaces std_msgs sensor_msgs rosgraph_msgs unique_identifier_msgs action_msgs lifecycle_msgs yaml-cpp; do
    ln -s "$types/include/$name" "$prefix/include/$name"
    for file in "$types/lib/lib$name".so*; do
      if [ -f "$file" ]; then ln -s "$file" "$prefix/lib/"; fi
    done
  done
  BIN_DIR="$prefix/bin" LWRCL_PREFIX="$prefix" "$bench/build_delivery.sh" fastdds
done
ROS_DOMAIN_ID=42 BENCH_CPUS=0-15 python3 "$bench/compare_profiles.py" "$root" --output profiles.csv
```

### Inter-process latency and memory

Use the same installations as the full run. Each trial starts the subscriber and publisher in separate processes and checks discovery before sending. The Native callback verifies the actual path for each sample. The 64-byte String uses a Unix datagram and the 640×480 mono8 Image uses sealed shared memory. The [fixed-size image test](#fixed-vga-ipc) includes the time to allocate or borrow and fill the image.

```bash
bench=./benchmarks/latency
mkdir run-ipc
ROS_DOMAIN_ID=42 BENCH_CPUS=0-15 "$bench/profile_native.py" --ipc-only \
  --modes native zenoh cyclone fast autosar ros-c ros-f ros-z --runs 5 \
  --output run-ipc/delivery.csv
"$bench/footprint.py" run-ipc/delivery.csv.maps --output run-ipc/footprint.csv
"$bench/report.py" run-ipc --ipc-only > run-ipc/summary.md
```

### Zenoh and Adaptive AUTOSAR

For just the two Zenoh stacks use `--modes zenoh ros-z`. Both use [the same session config](zenoh-client.json5), client mode, TCP loopback and a fresh local rmw_zenohd for each trial. This avoids direct peer discovery between processes. In one process, Zenoh can deliver locally. Both installations reported Zenoh C 1.10.1, with different binary sizes. The Jazzy run used rmw_zenoh_cpp 0.2.13. Its image tests logged a warning that Zenoh SHM watchdog threads could not raise scheduling priority. No claim is made that every sample traversed TCP.

The AUTOSAR mode sets `ARA_COM_EVENT_BINDING=iceoryx` and launches `/opt/iceoryx/bin/iox-roudi` per trial (override with `ROUDI_BIN`). Use an isolated deployment with the installed manifest mapping `/chatter` and `/camera/image`. AUTOSAR reports an offered event instead of a measured reader count and takes QoS from deployment. The receiver starts first and observed data are required. AUTOSAR loads the DDS and vsomeip libraries even with iceoryx selected. RouDi uses its built-in pool sizes. Its PSS includes those preallocated pools. Middleware internals can differ despite identical application code.

Each daemon inherits the driver’s CPU affinity. Only the endpoints are pinned by BENCH_CPUS. CPU and three memory snapshots are recorded separately for each daemon. Combined values add the two trial statistics before taking medians across runs. On-disk totals exclude the router and RouDi. Their resident code may share pages with the endpoints.

### Clean build timing

For the final measurements run `python3 benchmarks/latency/build_time.py --compact --runs 3 --jobs 2 --output run-optimized/build.csv` outside the latency test. Omit `--compact` for the standard Release baseline. This uses temporary build trees, builds just the wrapper target in Release and cleans it before every trial. Elapsed time includes compiler and linker execution. Filesystem caches are left warm. Set `NATIVE_LWRCL_PREFIX` for a non-default Native installation. Other backend prefixes follow the same convention, with hyphens replaced by underscores.

## What the numbers mean

The [same source](src/delivery.cpp) drives every mode. The `native` executable uses standalone CDR with no DDS runtime. The driver rejects a Native trial if middleware libraries are observed. `ros-c` and `ros-f` use the same ROS executable with rmw_cyclonedds_cpp and rmw_fastrtps_cpp respectively. ROS uses its default intra-process setting. CycloneDDS runs without the iceoryx profile. Fast DDS uses defaults. The middleware label makes no assertion about its internal data path.

- **Topology** — One publisher and one subscriber with best effort and depth 10. Local uses a single node with a spinning thread and a separate producer thread. IPC uses two processes on one host. Trials use fresh processes, a private Native directory and random topic names except for AUTOSAR. The publisher must report exactly one match before sending, subject to the AUTOSAR limitation above.
- **Payload** — A 64-byte String at 1,000 Hz or a 640 × 480 mono8 Image at 30 Hz. Both include an eight-digit sequence in their data. Sizes exclude metadata and wire overhead. The producer passes a unique pointer and the callback reads a const shared pointer. Native callbacks additionally check MessageInfo for local, UDS or SHM. The variable-length Image uses serialization for Native IPC, including when a memfd carries the bytes. This does not measure a fixed IDL loan.
- **Timing** — Linux monotonic timestamps immediately before publish and at callback entry are joined by sequence after the trial. This includes scheduling and callback dispatch. Allocation and preparation affect CPU and missed slots but precede the timestamp. No echo or clock synchronization across hosts is involved.
- **Load** — A fixed schedule starts after discovery. Discard the first second, measure four seconds, then allow 250 ms to drain. Count fully expired send slots as missed instead of sending catch-up bursts. Lost means published without a matching callback by shutdown. Late means received at or after the next scheduled slot. Late samples remain in latency statistics. Delivered Hz is unique deliveries divided by four seconds at this offered load. Saturation throughput requires a separate test.
- **Transmit schedule** — The Linux sender waits on absolute monotonic deadlines and skips fully expired slots. The p99 transmit delay measures time from scheduled slot start to the publish call for all sent samples, including those subsequently lost. This includes preparation even in the fixed-image test. Each missed slot is classified when first observed. Busy means the slot had expired on entering the loop, Wake means it expired during the wait, and Prepare means it expired during allocation or filling. A single overrun can account for several slots. These phases do not identify the cause of a scheduling delay. Older binaries provide no phase information, so their misses appear as Unknown. Older fixed-image logs lack publish timestamps, so their transmit delay is unavailable.
- **Statistics** — Each of five blocks runs the selected cases serially in shuffled order (Python seed 42). Use nearest-rank percentiles of unique deliveries per trial, then the median of each statistic across trials without trimming. Counts are summed. Each image trial has at most 120 observations, so p99 is sensitive to individual frames. The report shows trial p50 ranges. Individual p99s and minima are in the CSV. A failed trial aborts the run. The report checks all four conditions and run numbers per mode. Use matching `--runs` if changed.
- **Resources** — Count process CPU time over the timed window across all threads and both endpoints, with 100% equal to one logical CPU. Take the median of three snapshots at 25%, 50% and 75% of the window, summing processes first. PSS apportions shared pages, summed RSS can count them twice and VmSize includes reservations. Endpoint tables exclude the driver and external services.
- **Footprint** — Direct dependencies come from ELF DT_NEEDED. At the end of each timed window collect the union of mapped shared objects from both endpoints, including runtime plugins, the loader and system libraries. Count each resolved path once per mode across all trials. Report file bytes before and after GNU strip --strip-unneeded on temporary copies. Totals include the executable once. They describe observed files, excluding headers, tools, unused plugins and other installation files.

### Measurement environment, 2026-12-31

The run used [6857c47](https://github.com/tatsuyai713/lwrcl/commit/6857c472f0def72ee37044227b452e70d8af9ab1) with local changes to the shared headers and runtimes. The final matrix used `LWRCL_COMPACT_RELEASE=ON`; the earlier standard builds used the default OFF. On Linux these headers use `std::mutex`, thread-local callback state and 64-bit logger counters. The five LWRCL backends used the ALL profile. The test used freshly built wrappers in separate staging directories with the generated message types from the baseline. Native and Zenoh shared standalone CDR message types. Cyclone DDS and AUTOSAR shared Cyclone DDS message types. ROS 2 used the Jazzy packages with rclcpp 28.1.24.

The host ran Ubuntu 24.04.5 with kernel 7.0.0-56-generic on an Intel Core i7-14700K, powersave governor, with a desktop session active. Delivery applications used GCC 13.3, C++17 and `-O2`. The endpoints used CPUs 0–15 and ROS domain 42. Both Zenoh clients used the checked-in configuration. The router listened on loopback with `ZENOH_CONFIG_OVERRIDE='listen/endpoints=["tcp/127.0.0.1:7447"];scouting/multicast/enabled=false'`.

The final session ran 160 trials in five shuffled blocks. Each workload kept the LWRCL and ROS 2 programs for the same transport adjacent and alternated their order. The fixed images (15 trials) and clean wrapper builds (15 trials) ran separately. The five Fast DDS profiles (25 trials) belong to the earlier standard build session. Check the ELF manifest before attributing differences to the API layer. For source line counts, count physical lines including blanks and comments in C/C++ source files, headers and `.inc` files under `lwrcl/common` and each backend directory. Exclude build trees and templates.

## Fixed VGA IPC

[Fixed results](results/same-host/fixed.md) · [Trials](results/same-host/fixed.csv) · [ELF files](results/same-host/fixed-files.csv)

The existing FixedImageVgaMono8 IDL allows a separate comparison of CycloneDDS (fixed-c), Native with a unique pointer (native-fixed) and Native with a mapped loan (native-loan). All use the same IDL generated by idlc with the corresponding runtime, two processes and 30 Hz. The clock starts before allocation or borrowing and filling the array. This captures the producer cost of preparing a loan. Compare these three cases with each other. The callback checks the sequence, size and last byte without reading the full frame. An image processing workload that touches every page may incur additional costs.

```bash
bench=./benchmarks/latency
"$bench/build_delivery.sh" cyclonedds --fixed-ipc
"$bench/build_delivery.sh" native --fixed-ipc
ROS_DOMAIN_ID=42 "$bench/profile_native.py" --fixed-ipc --output run-delivery/fixed.csv
"$bench/footprint.py" run-delivery/fixed.csv.maps --output run-delivery/fixed-files.csv
"$bench/report.py" --fixed-ipc run-delivery > run-delivery/fixed.md
```

## CI

`profile_native.py --smoke --modes native` exercises all four combinations with shorter windows. Invalid payload markers, absent delivery, unexpected routes and duplicate delivery fail the check. Timing is diagnostic on shared runners. Run `python3 -m unittest discover -s benchmarks/latency` to test the accounting and aggregation.

## Ping-pong latency (half RTT)

The ping-pong programs report half of the measured round-trip time. These estimates use a receive-count stopping rule and are excluded from the one-way delivery tables.

Intra-process ping-pong latency measurement. `run_all.sh` runs every pattern whose binary is built:

- **lwrcl + CycloneDDS** (plain UDP configuration, no shared memory)
- **lwrcl + FastDDS**
- **lwrcl + Zenoh**
- **lwrcl + Adaptive AUTOSAR (iceoryx)** (`ARA_COM_EVENT_BINDING=iceoryx`, needs a running `iox-roudi`)
- **ROS 2 + CycloneDDS** (`rmw_cyclonedds_cpp`)
- **ROS 2 + FastDDS** (`rmw_fastrtps_cpp`)
- **ROS 2 + Zenoh** (`rmw_zenoh_cpp`; `run_all.sh` starts `rmw_zenohd` for the run)

### Methodology

- Single node: ping publisher, pong publisher, ping subscriber, pong subscriber
- 1 ms wall timer fires each ping with current `steady_clock` timestamp in payload
- Pong subscriber echoes message back immediately
- Ping subscriber receives echo and computes half RTT = (t2 − t1) / 2
- 2000 warm-up samples discarded; 10000 samples collected
- Results reported as the mean of the middle 5 out of 10 independent runs (trimmed mean)
- Pinned to CPUs 0-15 (the P-cores of an i7-14700K) with `taskset`; override with `BENCH_CPUS`
  (empty string disables pinning)

Other `run_all.sh` environment variables:

| Variable | Meaning |
|----------|---------|
| `BENCH_FILTER` | Only run patterns whose label contains this text (e.g. `Zenoh`) |
| `BIN_DIR` | Directory with the binaries (default `bin/`); also honoured by `build_lwrcl.sh` |
| `BENCH_LD_PREFIX` | Library directories searched first, e.g. a staged lwrcl install |

`build_lwrcl.sh` accepts `CYCLONEDDS_LIBS_PREFIX`, `FASTDDS_PREFIX`, `FASTDDS_LIBS_PREFIX`,
`ZENOH_PREFIX`, `ZENOH_LIBS_PREFIX` and `AUTOSAR_AP_LIBS_PREFIX` to build against a non-default install.

### Files

```
src/
  lwrcl_latency.cpp   — lwrcl version (uses ROS 2-style msg->data field)
  ros2_latency.cpp    — ROS 2 version (uses msg->data field)
build_lwrcl.sh        — Build lwrcl binaries (CycloneDDS + FastDDS + Zenoh + Adaptive AUTOSAR)
build_ros2.sh         — Build ROS 2 binary (single binary, rmw selected at runtime)
run_all.sh            — Run all patterns and print a summary table
bin/                  — Built binaries (created by build scripts)
```

### 1. Build

```bash
# Build lwrcl binaries (requires lwrcl installed for each backend)
./benchmarks/latency/build_lwrcl.sh

# Build ROS 2 binary (auto-detects /opt/ros/jazzy or /opt/ros/humble)
./benchmarks/latency/build_ros2.sh
```

### 2. Run

```bash
# Run all patterns (10 runs each, middle-5 mean summary table at end)
./benchmarks/latency/run_all.sh

# Run with custom number of runs (e.g. 10)
./benchmarks/latency/run_all.sh 10
```

### 3. Run individual patterns

```bash
# lwrcl + CycloneDDS
LD_LIBRARY_PATH=/opt/iceoryx/lib:/opt/cyclonedds/lib:/opt/cyclonedds-libs/lib \
  ./benchmarks/latency/bin/lat_lwrcl_cyclone

# lwrcl + FastDDS
LD_LIBRARY_PATH=/opt/fast-dds/lib:/opt/fast-dds-libs/lib \
  ./benchmarks/latency/bin/lat_lwrcl_fastdds

# lwrcl + Adaptive AUTOSAR (SOME/IP transport)
ARA_COM_EVENT_BINDING=vsomeip \
LD_LIBRARY_PATH=/opt/autosar-ap-libs/lib:/opt/autosar-ap/lib:/opt/cyclonedds/lib:/opt/iceoryx/lib:/opt/vsomeip/lib \
  ./benchmarks/latency/bin/lat_lwrcl_autosar

# lwrcl + Adaptive AUTOSAR (DDS transport)
ARA_COM_EVENT_BINDING=dds \
LD_LIBRARY_PATH=/opt/autosar-ap-libs/lib:/opt/autosar-ap/lib:/opt/cyclonedds/lib:/opt/iceoryx/lib:/opt/vsomeip/lib \
  ./benchmarks/latency/bin/lat_lwrcl_autosar

# lwrcl + Adaptive AUTOSAR (iceoryx transport — requires RouDi)
ARA_COM_EVENT_BINDING=iceoryx \
LD_LIBRARY_PATH=/opt/autosar-ap-libs/lib:/opt/autosar-ap/lib:/opt/cyclonedds/lib:/opt/iceoryx/lib:/opt/vsomeip/lib \
  ./benchmarks/latency/bin/lat_lwrcl_autosar

# ROS 2 + CycloneDDS
source /opt/ros/humble/setup.bash
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  ./benchmarks/latency/bin/lat_ros2

# ROS 2 + FastDDS
source /opt/ros/humble/setup.bash
RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  ./benchmarks/latency/bin/lat_ros2
```

### Local dispatch microbenchmark

From the repository root, build the standalone C++17 test with the same compiler and flags for both revisions.

```bash
c++ -std=c++17 -O3 -DNDEBUG -pthread -Ilwrcl/common/include \
  test/src/benchmark_inprocess.cpp -o /tmp/lwrcl-inprocess
/tmp/lwrcl-inprocess
```

Each cycle publishes a shared integer to a depth-one queue per reader and dispatches callbacks on the same thread. The idle case polls empty queues. After 2,000 warm-up cycles the test checks callback totals and reports median elapsed and process CPU time across seven batches of 30,000 cycles, plus average scalar `operator new` calls per cycle. The measurements cover local dispatch only. They exclude payload construction, serialization and interprocess transport. Compare runs on the same host under similar load.

On Linux the default benchmark polls synchronously. To include eventfd notifications, compile a second binary with `-DLWRCL_BENCHMARK_EVENTFD`. It obtains the wait descriptor before the first publish. This measures the notification cost after a wait set becomes active, without blocking the benchmark thread.

### Executor snapshot benchmark

```bash
c++ -std=c++17 -O3 -DNDEBUG -pthread -Ilwrcl/common/include \
  test/src/benchmark_executor_snapshot.cpp -o /tmp/lwrcl-executor-snapshot
/tmp/lwrcl-executor-snapshot
```

The test scans a stable list of 1 to 256 mock nodes. Each pass sums one integer per node and the test checks the final total. It reports process CPU time and scalar allocations per pass over 100,000 passes after one warm-up pass. For more than eight nodes the first pass builds a shared snapshot. Membership changes invalidate it, so graphs that add or remove nodes frequently also pay the rebuild cost.

The `entities` rows measure a separate scan of a node's subscriptions or timers. Each scan holds a reference to an immutable list and visits the most recently registered entity first. The first registration after a scan copies the existing list. Subsequent registrations before the next scan append directly. Registration costs are excluded from these rows.

### Native Unix datagram benchmark (Linux)

```bash
c++ -std=c++17 -O3 -DNDEBUG -pthread -Ilwrcl/common/include \
  test/src/benchmark_native_datagram.cpp -o /tmp/lwrcl-datagram
/tmp/lwrcl-datagram
```

Two contexts in one process exchange a scalar, a 4,096-byte string and a 20,000-byte byte vector over Unix datagram sockets. Each cycle publishes one prebuilt sample, polls once and verifies the callback payload. The benchmark warms up for 500 cycles and reports median process CPU time over seven batches of 5,000 cycles plus mean scalar allocations for publishing alone and for the complete cycle. It excludes cross-process scheduling and network latency.
