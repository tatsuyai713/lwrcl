# Latency Benchmarks

Intra-process ping-pong latency measurement. `run_all.sh` runs every pattern whose binary is built:

- **lwrcl + CycloneDDS** (plain UDP configuration, no shared memory)
- **lwrcl + FastDDS**
- **lwrcl + Zenoh**
- **lwrcl + Adaptive AUTOSAR (iceoryx)** (`ARA_COM_EVENT_BINDING=iceoryx`, needs a running `iox-roudi`)
- **ROS 2 + CycloneDDS** (`rmw_cyclonedds_cpp`)
- **ROS 2 + FastDDS** (`rmw_fastrtps_cpp`)
- **ROS 2 + Zenoh** (`rmw_zenoh_cpp`; `run_all.sh` starts `rmw_zenohd` for the run)

## Methodology

- Single node: ping publisher, pong publisher, ping subscriber, pong subscriber
- 1 ms wall timer fires each ping with current `steady_clock` timestamp in payload
- Pong subscriber echoes message back immediately
- Ping subscriber receives echo and computes one-way latency = (t2 − t1) / 2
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

## Files

```
src/
  lwrcl_latency.cpp   — lwrcl version (uses ROS 2-style msg->data field)
  ros2_latency.cpp    — ROS 2 version (uses msg->data field)
build_lwrcl.sh        — Build lwrcl binaries (CycloneDDS + FastDDS + Zenoh + Adaptive AUTOSAR)
build_ros2.sh         — Build ROS 2 binary (single binary, rmw selected at runtime)
run_all.sh            — Run all patterns and print a summary table
bin/                  — Built binaries (created by build scripts)
```

## Usage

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

## Notes

- On hybrid P-core/E-core CPUs (e.g. Intel 13th/14th gen), pinning to P-cores (`taskset -c 0-15 ./benchmarks/latency/run_all.sh 10`) eliminates OS core-migration jitter on light 1 ms timer workloads.
- In Docker containers, **p99 is dominated by OS scheduler jitter** (~450–625 µs for all
  backends). p50 and p90 are more representative of typical middleware behavior.
- The ROS 2 binary is a single executable; the backend is selected at runtime via
  `RMW_IMPLEMENTATION` environment variable.
