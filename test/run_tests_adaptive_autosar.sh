#!/bin/bash
# ===========================================================================
# run_tests_adaptive_autosar.sh – Build & run lwrcl gtest suite against
# Adaptive AUTOSAR
# ===========================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

AUTOSAR_AP_PREFIX="${AUTOSAR_AP_PREFIX:-/opt/autosar-ap}"
DDS_PREFIX="${DDS_PREFIX:-/opt/cyclonedds}"
ICEORYX_PREFIX="${ICEORYX_PREFIX:-/opt/iceoryx}"
VSOMEIP_PREFIX="${VSOMEIP_PREFIX:-/opt/vsomeip}"
LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/autosar-ap-libs}"
BUILD_DIR="${SCRIPT_DIR}/build-adaptive-autosar"
AUTOSAR_TEST_TIMEOUT="${AUTOSAR_TEST_TIMEOUT:-10}"
AUTOSAR_CYCLONEDDS_CONFIG="${BUILD_DIR}/autosar/cyclonedds-test.xml"
AUTOSAR_TEST_GEN_DIR="${BUILD_DIR}/autosar/generated"
AUTOSAR_TEST_MAPPING="${BUILD_DIR}/autosar/lwrcl_autosar_topic_mapping.yaml"
AUTOSAR_TEST_MANIFEST="${BUILD_DIR}/autosar/lwrcl_autosar_manifest.yaml"
AUTOSAR_TEST_PROXY_SKELETON="${AUTOSAR_TEST_GEN_DIR}/lwrcl_autosar_proxy_skeleton.hpp"
SOURCE_LWRCL_LIB_DIR="${ROOT_DIR}/lwrcl/build-adaptive-autosar/adaptive-autosar/lwrcl"
if command -v nproc >/dev/null 2>&1; then
    JOBS=$(nproc)
elif [ "$(uname -s)" = "Darwin" ]; then
    JOBS=$(sysctl -n hw.ncpu)
else
    JOBS=4
fi
ACTION="${1:-all}"
ROUDI_PID=""
ROUTING_MANAGER_PID=""

export PATH="${AUTOSAR_AP_PREFIX}/bin:${DDS_PREFIX}/bin:${ICEORYX_PREFIX}/bin:${VSOMEIP_PREFIX}/bin:${PATH}"
export ARA_COM_EVENT_BINDING="${ARA_COM_EVENT_BINDING:-dds}"
export LWRCL_SKIP_ARA_CORE_INIT="${LWRCL_SKIP_ARA_CORE_INIT:-1}"
if [ -d "${SOURCE_LWRCL_LIB_DIR}" ]; then
    export LD_LIBRARY_PATH="${SOURCE_LWRCL_LIB_DIR}:${LWRCL_PREFIX}/lib:${AUTOSAR_AP_PREFIX}/lib:${ICEORYX_PREFIX}/lib:${DDS_PREFIX}/lib:${VSOMEIP_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
    export DYLD_LIBRARY_PATH="${SOURCE_LWRCL_LIB_DIR}:${LWRCL_PREFIX}/lib:${AUTOSAR_AP_PREFIX}/lib:${ICEORYX_PREFIX}/lib:${DDS_PREFIX}/lib:${VSOMEIP_PREFIX}/lib:${DYLD_LIBRARY_PATH:-}"
else
    export LD_LIBRARY_PATH="${LWRCL_PREFIX}/lib:${AUTOSAR_AP_PREFIX}/lib:${ICEORYX_PREFIX}/lib:${DDS_PREFIX}/lib:${VSOMEIP_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
    export DYLD_LIBRARY_PATH="${LWRCL_PREFIX}/lib:${AUTOSAR_AP_PREFIX}/lib:${ICEORYX_PREFIX}/lib:${DDS_PREFIX}/lib:${VSOMEIP_PREFIX}/lib:${DYLD_LIBRARY_PATH:-}"
fi

terminate_pid() {
    local pid="$1"
    local timeout_seconds="${2:-2}"

    if [ -z "$pid" ] || ! kill -0 "$pid" 2>/dev/null; then
        return 0
    fi

    kill -TERM "$pid" 2>/dev/null || true
    local start_time=$SECONDS
    while kill -0 "$pid" 2>/dev/null; do
        if [ $((SECONDS - start_time)) -ge "$timeout_seconds" ]; then
            kill -KILL "$pid" 2>/dev/null || true
            break
        fi
        sleep 0.1
    done
    wait "$pid" 2>/dev/null || true
}

cleanup_runtime() {
    if [ -n "${ROUTING_MANAGER_PID}" ] && kill -0 "${ROUTING_MANAGER_PID}" 2>/dev/null; then
        terminate_pid "${ROUTING_MANAGER_PID}"
        ROUTING_MANAGER_PID=""
    fi
    if [ -n "${ROUDI_PID}" ] && kill -0 "${ROUDI_PID}" 2>/dev/null; then
        terminate_pid "${ROUDI_PID}"
        ROUDI_PID=""
    fi
    pkill -x autosar_vsomeip_routing_manager >/dev/null 2>&1 || true
    pkill -x iox-roudi >/dev/null 2>&1 || true
}

start_runtime() {
    if [ -x "${ICEORYX_PREFIX}/bin/iox-roudi" ] && ! pgrep -x iox-roudi >/dev/null 2>&1; then
        "${ICEORYX_PREFIX}/bin/iox-roudi" > /tmp/lwrcl_test_adaptive_iox_roudi.log 2>&1 &
        ROUDI_PID=$!
    fi
    if [ -x "${AUTOSAR_AP_PREFIX}/bin/autosar_vsomeip_routing_manager" ] \
       && ! pgrep -x autosar_vsomeip_routing_manager >/dev/null 2>&1; then
        "${AUTOSAR_AP_PREFIX}/bin/autosar_vsomeip_routing_manager" > /tmp/lwrcl_test_adaptive_routing_manager.log 2>&1 &
        ROUTING_MANAGER_PID=$!
    fi
    sleep 1
}

write_cyclonedds_test_config() {
    mkdir -p "$(dirname "${AUTOSAR_CYCLONEDDS_CONFIG}")"
    cat > "${AUTOSAR_CYCLONEDDS_CONFIG}" <<'CYCLONEDDS_XML'
<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain Id="any">
    <General>
      <Interfaces>
        <NetworkInterface address="127.0.0.1" multicast="true" />
      </Interfaces>
      <AllowMulticast>true</AllowMulticast>
    </General>
  </Domain>
</CycloneDDS>
CYCLONEDDS_XML
}

run_with_timeout() {
    local timeout_seconds="$1"
    local log_file="$2"
    shift 2

    local pid
    local kill_target
    if command -v setsid >/dev/null 2>&1; then
        setsid "$@" > "$log_file" 2>&1 &
        pid=$!
        kill_target="-$pid"
    else
        "$@" > "$log_file" 2>&1 &
        pid=$!
        kill_target="$pid"
    fi
    local start_time=$SECONDS

    while kill -0 "$pid" 2>/dev/null; do
        if [ $((SECONDS - start_time)) -ge "$timeout_seconds" ]; then
            kill -TERM "$kill_target" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
            sleep 1
            kill -KILL "$kill_target" 2>/dev/null || kill -KILL "$pid" 2>/dev/null || true
            wait "$pid" 2>/dev/null || true
            return 124
        fi
        sleep 0.2
    done

    wait "$pid"
}

trap cleanup_runtime EXIT INT TERM

show_usage() {
    echo "Usage: $0 [build|run|clean|all]"
    echo "  build  – configure & compile tests"
    echo "  run    – run ctest (build first if needed)"
    echo "  clean  – remove build directory"
    echo "  all    – build + run (default)"
}

do_build() {
    if ! command -v autosar-generate-comm-manifest >/dev/null 2>&1; then
        echo "[ERROR] autosar-generate-comm-manifest not found. Ensure ${AUTOSAR_AP_PREFIX}/bin is in PATH." >&2
        exit 1
    fi
    if ! command -v autosar-generate-proxy-skeleton >/dev/null 2>&1; then
        echo "[ERROR] autosar-generate-proxy-skeleton not found. Ensure ${AUTOSAR_AP_PREFIX}/bin is in PATH." >&2
        exit 1
    fi

    mkdir -p "${AUTOSAR_TEST_GEN_DIR}"
    autosar-generate-comm-manifest \
        --apps-root "${SCRIPT_DIR}" \
        --output-mapping "${AUTOSAR_TEST_MAPPING}" \
        --output-manifest "${AUTOSAR_TEST_MANIFEST}" \
        --event-binding "${ARA_COM_EVENT_BINDING}" \
        --print-summary
    python3 - "${AUTOSAR_TEST_MAPPING}" <<'PY'
import copy
import hashlib
import json
import sys

mapping_path = sys.argv[1]
with open(mapping_path, "r", encoding="utf-8") as f:
    raw_text = f.read()
try:
    mapping = json.loads(raw_text)
except json.JSONDecodeError:
    import yaml
    mapping = yaml.safe_load(raw_text)

topics = mapping.setdefault("topic_mappings", [])

def used_ints(key):
    values = set()
    for topic in topics:
        ara = topic.get("ara", {})
        value = ara.get(key)
        if value is None:
            continue
        try:
            values.add(int(str(value), 0))
        except ValueError:
            pass
    return values

def allocate_u16(base, span, seed, used):
    digest = int(hashlib.sha1(seed.encode("utf-8")).hexdigest()[:8], 16)
    for offset in range(span):
        candidate = base + ((digest + offset) % span)
        if candidate not in used:
            used.add(candidate)
            return candidate
    raise SystemExit(f"unable to allocate AUTOSAR id for {seed}")

def format_hex(value):
    return f"0x{value:04X}"

def add_topic_mapping(
    ros_topic,
    dds_topic,
    type_name,
    service_interface,
    instance_specifier,
    event,
    service_id,
    event_group_id,
    event_id,
):
    if any(t.get("dds_topic") == dds_topic for t in topics):
        return
    token = dds_topic
    for prefix in ("rt/", "rq/", "rr/", "rp/"):
        if token.startswith(prefix):
            token = token[len(prefix):]
            break
    token = token.strip("/").replace("/", "_") or "root"
    topics.append(
        {
            "ros_topic": ros_topic,
            "dds_topic": dds_topic,
            "type_name": type_name,
            "ara": {
                "service_interface": service_interface,
                "instance_specifier": instance_specifier,
                "event": event,
                "event_binding": "dds",
                "service_interface_id": format_hex(service_id),
                "service_instance_id": format_hex(0x0001),
                "event_group_id": format_hex(event_group_id),
                "event_id": format_hex(event_id),
                "major_version": 1,
                "minor_version": 0,
                "dds_domain_id": 0,
                "iceoryx_service": token,
                "iceoryx_instance": "adaptive",
                "iceoryx_event": "status",
                "iceoryx_runtime_name": "adaptive_autosar_ara_com",
                "iceoryx_history_capacity": 0,
                "iceoryx_queue_capacity": 256,
                "iceoryx_history_request": 0,
            },
        }
    )

if not any(t.get("dds_topic") == "rt/test_ns/chatter" for t in topics):
    base = next(
        (
            t
            for t in topics
            if t.get("dds_topic") == "rt/chatter"
            and t.get("type_name") == "std_msgs::msg::String"
        ),
        None,
    )
    if base is None:
        raise SystemExit("missing base AUTOSAR mapping for rt/chatter")

    alias = copy.deepcopy(base)
    alias["ros_topic"] = "/test_ns/chatter"
    alias["dds_topic"] = "rt/test_ns/chatter"
    ara = alias.setdefault("ara", {})
    suffix = "test_ns_chatter"
    digest = int(hashlib.sha1(alias["dds_topic"].encode("utf-8")).hexdigest()[:4], 16)
    ara["service_interface"] = f"Ros2Msg_std_msgs_msg_String_{suffix}"
    ara["instance_specifier"] = "/autosar/ros2/topic/test_ns/chatter"
    ara["service_interface_id"] = f"0x{0x3000 | (digest & 0x0fff):04X}"
    ara["event_id"] = f"0x{0x8000 | (digest & 0x0fff):04X}"
    ara["iceoryx_service"] = suffix
    topics.append(alias)

used_service_ids = used_ints("service_interface_id")
used_event_ids = used_ints("event_id")
service_name = "test_camera_service"
service_type = "sensor_msgs::srv::SetCameraInfo"
interface_key = f"srv:{service_type}:/{service_name}"
existing_service_ids = []
for topic in topics:
    if topic.get("dds_topic") in {
        "rp/test_camera_service_Request",
        "rp/test_camera_service_Response",
    }:
        value = topic.get("ara", {}).get("service_interface_id")
        if value is not None:
            try:
                existing_service_ids.append(int(str(value), 0))
            except ValueError:
                pass
service_id = existing_service_ids[0] if existing_service_ids else allocate_u16(0x5000, 0x1000, interface_key, used_service_ids)
req_event_id = allocate_u16(0x8100, 0x0700, interface_key + ":req", used_event_ids)
res_event_id = allocate_u16(0x8800, 0x0700, interface_key + ":res", used_event_ids)
interface_name = "Ros2Srv_sensor_msgs_srv_SetCameraInfo_test_camera_service"
instance_specifier = "/autosar/ros2/service/test_camera_service"
add_topic_mapping(
    "/test_camera_service_Request",
    "rp/test_camera_service_Request",
    "sensor_msgs::srv::SetCameraInfo_Request",
    interface_name,
    instance_specifier,
    "request",
    service_id,
    0x0001,
    req_event_id,
)
add_topic_mapping(
    "/test_camera_service_Response",
    "rp/test_camera_service_Response",
    "sensor_msgs::srv::SetCameraInfo_Response",
    interface_name,
    instance_specifier,
    "response",
    service_id,
    0x0002,
    res_event_id,
)

with open(mapping_path, "w", encoding="utf-8") as f:
    json.dump(mapping, f, indent=2)
    f.write("\n")
PY
    autosar-generate-proxy-skeleton \
        --mapping "${AUTOSAR_TEST_MAPPING}" \
        --output "${AUTOSAR_TEST_PROXY_SKELETON}" \
        --namespace autosar_generated \
        --print-summary

    echo "=== [Adaptive AUTOSAR] Configuring tests ==="
    cmake \
        -S "${SCRIPT_DIR}" \
        -B "${BUILD_DIR}" \
        -DCMAKE_BUILD_TYPE=Debug \
        -DDDS_BACKEND=adaptive-autosar \
        -DAUTOSAR_AP_PREFIX="${AUTOSAR_AP_PREFIX}" \
        -DDDS_PREFIX="${DDS_PREFIX}" \
        -DICEORYX_PREFIX="${ICEORYX_PREFIX}" \
        -DVSOMEIP_PREFIX="${VSOMEIP_PREFIX}" \
        -DLWRCL_INSTALL_PREFIX="${LWRCL_PREFIX}" \
        -DAUTOSAR_GENERATED_PROXY_SKELETON_DIR="${AUTOSAR_TEST_GEN_DIR}" \
        -DCMAKE_PREFIX_PATH="${AUTOSAR_AP_PREFIX}/lib/cmake/AdaptiveAutosarAP;${DDS_PREFIX}/lib/cmake;${ICEORYX_PREFIX}/lib/cmake;${VSOMEIP_PREFIX}/lib/cmake" \
        -Dyaml-cpp_DIR="${LWRCL_PREFIX}/lib/cmake/yaml-cpp/"

    echo "=== [Adaptive AUTOSAR] Building tests ==="
    cmake --build "${BUILD_DIR}" -j "${JOBS}"
}

do_run() {
    if [ ! -d "${BUILD_DIR}" ]; then
        echo "Build directory not found – building first..."
        do_build
    fi

    echo "=== [Adaptive AUTOSAR] Running tests ==="
    write_cyclonedds_test_config
    export CYCLONEDDS_URI="file://${AUTOSAR_CYCLONEDDS_CONFIG}"
    cd "${BUILD_DIR}"
    RESULT=0
    total=0
    failed=0
    test_names=()
    if [ ! -f CTestTestfile.cmake ]; then
        echo "[ERROR] CTestTestfile.cmake not found in ${BUILD_DIR}" >&2
        return 1
    fi
    while IFS= read -r test_name; do
        [ -n "$test_name" ] && test_names+=("$test_name")
    done < <(
        sed -nE 's/^add_test\(\[?([^] )]+)\]?.*$/\1/p' CTestTestfile.cmake
    )
    if [ "${#test_names[@]}" -eq 0 ]; then
        echo "[ERROR] No tests found in CTestTestfile.cmake" >&2
        return 1
    fi

    for test_name in "${test_names[@]}"; do
        if [ ! -x "./${test_name}" ]; then
            echo "[FAIL] ${test_name}: executable not found"
            RESULT=1
            failed=$((failed + 1))
            continue
        fi

        suite=""
        list_log="/tmp/lwrcl_test_adaptive_${test_name}_list.log"
        set +e
        run_with_timeout "${AUTOSAR_TEST_TIMEOUT}" "$list_log" "./${test_name}" --gtest_list_tests
        list_status=$?
        set -e
        if [ "$list_status" -eq 124 ]; then
            echo "[FAIL] ${test_name}: --gtest_list_tests timed out after ${AUTOSAR_TEST_TIMEOUT}s"
            echo "       log: ${list_log}"
            sed -n '1,220p' "$list_log"
            RESULT=1
            failed=$((failed + 1))
            continue
        elif [ "$list_status" -ne 0 ]; then
            echo "[FAIL] ${test_name}: --gtest_list_tests failed with status ${list_status}"
            echo "       log: ${list_log}"
            sed -n '1,220p' "$list_log"
            RESULT=1
            failed=$((failed + 1))
            continue
        fi

        while IFS= read -r line; do
            if [[ "$line" =~ ^[A-Za-z_][A-Za-z0-9_/]*\.$ ]]; then
                suite="${line}"
            elif [[ "$line" == "  "* && -n "$suite" ]]; then
                case_name="$(printf '%s' "$line" | sed -E 's/^  //; s/[[:space:]]+#.*$//')"
                [ -z "$case_name" ] && continue
                filter="${suite}${case_name}"
                total=$((total + 1))
                log="/tmp/lwrcl_test_adaptive_${test_name}_${suite}${case_name}.log"
                log="${log//\//_}"

                echo "== RUN ${test_name} --gtest_filter=${filter}"
                cleanup_runtime
                start_runtime
                set +e
                run_with_timeout "${AUTOSAR_TEST_TIMEOUT}" "$log" "./${test_name}" "--gtest_filter=${filter}"
                status=$?
                set -e
                cleanup_runtime

                if [ "$status" -eq 124 ]; then
                    echo "[FAIL] ${filter} (timeout after ${AUTOSAR_TEST_TIMEOUT}s)"
                    echo "       log: ${log}"
                    sed -n '1,220p' "$log"
                    RESULT=1
                    failed=$((failed + 1))
                elif [ "$status" -ge 128 ]; then
                    echo "[FAIL] ${filter} (terminated by signal $((status - 128)), exit=${status})"
                    echo "       log: ${log}"
                    sed -n '1,220p' "$log"
                    RESULT=1
                    failed=$((failed + 1))
                elif grep -q "\\[  FAILED  \\]" "$log"; then
                    echo "[FAIL] ${filter}"
                    echo "       log: ${log}"
                    sed -n '1,220p' "$log"
                    RESULT=1
                    failed=$((failed + 1))
                elif [ "$status" -eq 0 ] && { grep -q "\\[       OK \\]" "$log" || grep -q "\\[  PASSED  \\]" "$log"; }; then
                    echo "[ OK ] ${filter}"
                else
                    echo "[FAIL] ${filter} (exit=${status})"
                    echo "       log: ${log}"
                    sed -n '1,220p' "$log"
                    RESULT=1
                    failed=$((failed + 1))
                fi
            fi
        done < "$list_log"
    done

    echo ""
    if [ $RESULT -eq 0 ]; then
        echo "=== ALL Adaptive AUTOSAR TESTS PASSED (${total}) ==="
    else
        echo "=== SOME Adaptive AUTOSAR TESTS FAILED (${failed}/${total}) ==="
    fi
    return $RESULT
}

do_clean() {
    rm -rf "${BUILD_DIR}"
    echo "Cleaned ${BUILD_DIR}"
}

case "${ACTION}" in
    build) do_build ;;
    run)   do_run ;;
    clean) do_clean ;;
    all)   do_build && do_run ;;
    *)     show_usage; exit 1 ;;
esac
