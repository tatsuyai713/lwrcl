#!/bin/bash
# Run the latency benchmark patterns and print a summary table.
# Each pattern runs RUNS times; the summary is the mean of the middle 5 runs.
#
# Usage:
#   ./run_all.sh [RUNS]   (default: 10)
#
# Environment:
#   BENCH_CPUS    CPU list for taskset (default: 0-15, the P-cores of the
#                 reference host). Set to an empty string to disable pinning.
#   BENCH_FILTER  Only run patterns whose label contains this text.
#   BIN_DIR       Directory holding the binaries (default: ./bin).
#   BENCH_LD_PREFIX  Extra library directories searched first (for example a
#                 staged lwrcl install that is not under /opt yet).
#
# Prerequisites: build binaries first with build_lwrcl.sh and build_ros2.sh.
# Patterns whose binary (or runtime) is missing are skipped.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BIN="${BIN_DIR:-${SCRIPT_DIR}/bin}"
RUNS="${1:-10}"
BENCH_CPUS="${BENCH_CPUS-0-15}"
BENCH_FILTER="${BENCH_FILTER:-}"
LDP="${BENCH_LD_PREFIX:+${BENCH_LD_PREFIX}:}"
if [ -z "${ROS_ROOT:-}" ]; then
    if [ -f "/opt/ros/jazzy/setup.bash" ]; then
        ROS_ROOT="/opt/ros/jazzy"
    else
        ROS_ROOT="/opt/ros/humble"
    fi
fi

# Colour helpers (skip if not a tty)
if [ -t 1 ]; then
    BOLD="\033[1m"; RESET="\033[0m"
else
    BOLD=""; RESET=""
fi

PIN=()
if [ -n "${BENCH_CPUS}" ] && command -v taskset >/dev/null 2>&1; then
    PIN=(taskset -c "${BENCH_CPUS}")
fi

# trimmed mean of middle 5 values (or all if fewer than 5)
trimmed_mean5() {
    echo "$@" | tr ' ' '\n' | grep -v '^$' | sort -n | awk '
    { a[NR] = $1 }
    END {
        n = NR
        if (n == 0) { printf "-"; exit }
        if (n <= 5) {
            s = 1; e = n
        } else {
            s = int((n - 5) / 2) + 1
            e = s + 4
        }
        sum = 0; cnt = 0
        for (i = s; i <= e; i++) { sum += a[i]; cnt++ }
        printf "%.1f", sum / cnt
    }'
}

LABELS=()
declare -A RES_P50 RES_P90 RES_P99 RES_MIN

run_bench() {
    local label="$1"; shift
    local cmd=("$@")
    if [ -n "${BENCH_FILTER}" ] && [[ "${label}" != *"${BENCH_FILTER}"* ]]; then
        return
    fi
    echo -e "${BOLD}=== ${label} ===${RESET}"
    local p50s=() p90s=() p99s=() mins=()
    for i in $(seq 1 "${RUNS}"); do
        local out
        out=$(timeout 90 "${PIN[@]}" "${cmd[@]}")
        local p50 p90 p99 mn
        p50=$(echo "$out" | awk '/^p50:/{printf "%.1f", $2}')
        p90=$(echo "$out" | awk '/^p90:/{printf "%.1f", $2}')
        p99=$(echo "$out" | awk '/^p99:/{printf "%.1f", $2}')
        mn=$(echo "$out"  | awk '/^Min:/{printf "%.1f", $2}')
        if [[ -z "$p50" || -z "$p90" || -z "$p99" || -z "$mn" ]]; then
            echo "  run $i: failed"
            return 1
        fi
        echo "  run $i: p50=${p50} p90=${p90} p99=${p99} Min=${mn} us"
        p50s+=("$p50"); p90s+=("$p90"); p99s+=("$p99"); mins+=("$mn")
    done
    LABELS+=("${label}")
    RES_P50[$label]=$(trimmed_mean5 "${p50s[@]}")
    RES_P90[$label]=$(trimmed_mean5 "${p90s[@]}")
    RES_P99[$label]=$(trimmed_mean5 "${p99s[@]}")
    RES_MIN[$label]=$(trimmed_mean5 "${mins[@]}")
    echo "  → middle-5 mean:  p50=${RES_P50[$label]}  p90=${RES_P90[$label]}  p99=${RES_P99[$label]}  Min=${RES_MIN[$label]} us"
    echo ""
}

have_bin() {
    if [ -x "$1" ]; then
        return 0
    fi
    echo "Skipping $(basename "$1"): not built (run build_lwrcl.sh / build_ros2.sh)."
    return 1
}

# Plain CycloneDDS configuration (UDP, no shared memory) so the result does not
# depend on whether an iceoryx RouDi happens to be running.
CYCLONE_PLAIN_URI="<CycloneDDS><Domain><General><AllowMulticast>default</AllowMulticast></General></Domain></CycloneDDS>"

# ── lwrcl ─────────────────────────────────────────────────────────────────────
if have_bin "${BIN}/lat_lwrcl_cyclone"; then
    run_bench "lwrcl + CycloneDDS" env \
        CYCLONEDDS_URI="${CYCLONE_PLAIN_URI}" \
        LD_LIBRARY_PATH="${LDP}/opt/iceoryx/lib:/opt/cyclonedds/lib:/opt/cyclonedds-libs/lib:${LD_LIBRARY_PATH:-}" \
        "${BIN}/lat_lwrcl_cyclone"
fi

if have_bin "${BIN}/lat_lwrcl_fastdds"; then
    run_bench "lwrcl + FastDDS" env \
        LD_LIBRARY_PATH="${LDP}/opt/fast-dds/lib:/opt/fast-dds-libs/lib:${LD_LIBRARY_PATH:-}" \
        "${BIN}/lat_lwrcl_fastdds"
fi

if have_bin "${BIN}/lat_lwrcl_zenoh"; then
    run_bench "lwrcl + Zenoh" env \
        LD_LIBRARY_PATH="${LDP}/opt/zenoh-libs/lib:/opt/zenoh/lib:${LD_LIBRARY_PATH:-}" \
        "${BIN}/lat_lwrcl_zenoh"
fi

if have_bin "${BIN}/lat_lwrcl_autosar"; then
    if pgrep -x iox-roudi >/dev/null 2>&1; then
        run_bench "lwrcl + AUTOSAR (iceoryx)" env \
            ARA_COM_EVENT_BINDING=iceoryx \
            LD_LIBRARY_PATH="${LDP}/opt/autosar-ap-libs/lib:/opt/autosar-ap/lib:/opt/cyclonedds/lib:/opt/iceoryx/lib:/opt/vsomeip/lib:${LD_LIBRARY_PATH:-}" \
            "${BIN}/lat_lwrcl_autosar"
    else
        echo "Skipping lwrcl + AUTOSAR (iceoryx): start /opt/iceoryx/bin/iox-roudi first."
    fi
fi

# ── ROS 2 ─────────────────────────────────────────────────────────────────────
ZENOHD_PID=""
cleanup_zenohd() {
    if [ -n "${ZENOHD_PID}" ]; then
        kill "${ZENOHD_PID}" 2>/dev/null || true
        wait "${ZENOHD_PID}" 2>/dev/null || true
    fi
}
trap cleanup_zenohd EXIT

if [ -f "${ROS_ROOT}/setup.bash" ] && have_bin "${BIN}/lat_ros2"; then
    # Temporarily disable nounset so ROS 2 setup.bash can use unset variables
    set +u
    # shellcheck disable=SC1091
    source "${ROS_ROOT}/setup.bash"
    set -u

    if [ -f "${ROS_ROOT}/lib/librmw_cyclonedds_cpp.so" ]; then
        run_bench "ROS 2 + CycloneDDS" env \
            CYCLONEDDS_URI="${CYCLONE_PLAIN_URI}" \
            LD_LIBRARY_PATH="${LDP}/opt/iceoryx/lib:${ROS_ROOT}/lib:${LD_LIBRARY_PATH:-}" \
            RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
            "${BIN}/lat_ros2"
    fi

    if [ -f "${ROS_ROOT}/lib/librmw_fastrtps_cpp.so" ]; then
        run_bench "ROS 2 + FastDDS" env \
            LD_LIBRARY_PATH="${ROS_ROOT}/lib:${LD_LIBRARY_PATH:-}" \
            RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
            "${BIN}/lat_ros2"
    fi

    if [ -f "${ROS_ROOT}/lib/librmw_zenoh_cpp.so" ]; then
        # rmw_zenoh_cpp expects a router; start one for the duration of the run.
        if [ -z "${BENCH_FILTER}" ] || [[ "ROS 2 + Zenoh" == *"${BENCH_FILTER}"* ]]; then
            if [ -x "${ROS_ROOT}/lib/rmw_zenoh_cpp/rmw_zenohd" ]; then
                "${ROS_ROOT}/lib/rmw_zenoh_cpp/rmw_zenohd" >/dev/null 2>&1 &
                ZENOHD_PID=$!
                sleep 2
            fi
        fi
        run_bench "ROS 2 + Zenoh" env \
            LD_LIBRARY_PATH="${ROS_ROOT}/lib:${LD_LIBRARY_PATH:-}" \
            RMW_IMPLEMENTATION=rmw_zenoh_cpp \
            "${BIN}/lat_ros2"
        cleanup_zenohd
        ZENOHD_PID=""
    fi
else
    echo "Skipping ROS 2 patterns (${ROS_ROOT} or ${BIN}/lat_ros2 not found)."
fi

# ── Summary table ─────────────────────────────────────────────────────────────
echo ""
echo -e "${BOLD}Latency summary (half RTT proxy) [µs]${RESET}"
printf "%-28s %8s %8s %8s %8s\n" "Pattern" "p50" "p90" "p99" "Min"
printf "%-28s %8s %8s %8s %8s\n" "----------------------------" "--------" "--------" "--------" "--------"
for label in "${LABELS[@]}"; do
    printf "%-28s %8s %8s %8s %8s\n" "${label}" \
        "${RES_P50[$label]}" "${RES_P90[$label]}" "${RES_P99[$label]}" "${RES_MIN[$label]}"
done
echo ""
echo "Conditions: ${RUNS} runs × 10000 samples (2000 warm-up), 1 ms timer, std_msgs::msg::String"
echo "Each value = mean of the middle 5 runs out of ${RUNS}.${PIN[*]:+ Pinned with: ${PIN[*]}}"
