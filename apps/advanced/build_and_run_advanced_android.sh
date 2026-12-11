#!/bin/bash
# Build advanced examples for Android targets (Android counterpart of
# build_and_run_advanced_qnx.sh). "run" deploys the example with adb and runs
# it on the connected device.
#
# Usage: ./build_and_run_advanced_android.sh <fastdds|zenoh> [build|run|list|clean|all] [target] [-- args...]
#        add x86_64 to use the x86_64 build (arm64-v8a is the default)
#
# Requires lwrcl for Android in ${ANDROID_PREFIX} (./build_all_android.sh <backend>).
# Host tools: fastddsgen (fastdds) or CycloneDDS idlc (zenoh, IDLC_PREFIX).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APPS_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
ROOT_DIR="$(cd "${APPS_DIR}/.." && pwd)"

# shellcheck source=../../scripts/android_common.sh
source "${ROOT_DIR}/scripts/android_common.sh"
# ABI selection: arm64-v8a (default) | x86_64, anywhere in the args.
lwrcl_android_extract_target_args "$@"
set -- ${LWRCL_ANDROID_REST_ARGS[@]+"${LWRCL_ANDROID_REST_ARGS[@]}"}

BACKEND="${1:-}"
ACTION="${2:-all}"
TARGET="${3:-}"

TARGETS=(video_stream_pipeline diagnostic_aggregator adaptive_image_pipeline state_machine_controller)

show_usage() {
    cat <<EOF
Usage: $0 <fastdds|zenoh> [action] [target] [arm64-v8a|x86_64] [-- args...]

Actions:
  build              - Cross-build the advanced examples and install them to
                       \${ANDROID_PREFIX}/bin/advanced
  run <target>       - Deploy <target> to the device with adb and run it
  list               - List available executables
  clean              - Remove the build directory
  all                - Build only (default)

Targets (for 'run'):
$(printf '  %s\n' "${TARGETS[@]}")

Examples:
  $0 zenoh build
  $0 zenoh run video_stream_pipeline
  $0 fastdds run diagnostic_aggregator -- --params-file config/diagnostic_aggregator.yaml
  ZENOH_ROUTER=tcp/192.168.1.10:7447 $0 zenoh run state_machine_controller
EOF
}

if [ "$BACKEND" != "fastdds" ] && [ "$BACKEND" != "zenoh" ]; then
    show_usage
    exit 1
fi

LWRCL_ROOT="${ROOT_DIR}"
LWRCL_ANDROID_BACKEND="${BACKEND}"
if [ "$ACTION" = "clean" ] || [ "$ACTION" = "list" ] || [ "$ACTION" = "run" ]; then
    LWRCL_ANDROID_ACTION="clean"   # no prefix creation / dependency checks
fi
lwrcl_android_setup

BUILD_DIR="${APPS_DIR}/build_android-advanced/${BACKEND}/${ANDROID_ABI}"

if [ "$ACTION" = "clean" ]; then
    rm -rf "${BUILD_DIR}"
    echo "Cleaned ${BUILD_DIR}"
    exit 0
fi

if [ "$ACTION" = "list" ]; then
    echo "Available advanced examples (Android build will create these):"
    printf '  %s\n' "${TARGETS[@]}"
    exit 0
fi

if [ "$ACTION" = "build" ] || [ "$ACTION" = "all" ]; then
    if [ ! -f "${ANDROID_PREFIX}/lib/liblwrcl.so" ]; then
        echo "[ERROR] lwrcl for Android not found in ${ANDROID_PREFIX}." >&2
        echo "        Run: ANDROID_ABI=${ANDROID_ABI} ./build_all_android.sh ${BACKEND}" >&2
        exit 1
    fi

    EXTRA_ARGS=()
    if [ "$BACKEND" = "fastdds" ]; then
        lwrcl_android_setup_fastddsgen
    else
        IDLC_PREFIX="${IDLC_PREFIX:-/opt/cyclonedds}"
        if [ ! -x "${IDLC_PREFIX}/bin/idlc" ]; then
            echo "[ERROR] Host idlc not found in ${IDLC_PREFIX}/bin (set IDLC_PREFIX)." >&2
            exit 1
        fi
        export PATH="${IDLC_PREFIX}/bin:${PATH}"
        export LD_LIBRARY_PATH="${IDLC_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
        EXTRA_ARGS+=(-DDDS_PREFIX="${IDLC_PREFIX}")
    fi

    cmake -S "${APPS_DIR}" -B "${BUILD_DIR}" \
        "${LWRCL_ANDROID_CMAKE_ARGS[@]}" \
        "${LWRCL_ANDROID_BACKEND_CMAKE_ARGS[@]}" \
        -DLWRCL_BUILD_ADVANCED=ON \
        ${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}

    for t in "${TARGETS[@]}"; do
        cmake --build "${BUILD_DIR}" --target "${t}" -j "${JOBS}"
    done

    # Install only the advanced examples (and their config/).
    cmake --install "${BUILD_DIR}/advanced" --prefix "${ANDROID_PREFIX}"

    echo "=== Android advanced build complete: ${ANDROID_PREFIX}/bin/advanced ==="
    exit 0
fi

if [ "$ACTION" = "run" ]; then
    if [ -z "${TARGET}" ]; then
        echo "Specify the target to run:"
        printf '  %s\n' "${TARGETS[@]}"
        exit 1
    fi
    exe="${ANDROID_PREFIX}/bin/advanced/${TARGET}"
    if [ ! -f "${exe}" ]; then
        echo "Executable not found: ${exe} (run '$0 ${BACKEND} build' first)"
        exit 1
    fi
    shift 3
    if [ "${1:-}" = "--" ]; then
        shift
    fi
    exec "${ROOT_DIR}/deploy_android.sh" "${BACKEND}" run "${exe}" "$@"
fi

show_usage
exit 1
