#!/usr/bin/env bash
# ===========================================================================
# run_tests_zenoh.sh – Build & run lwrcl gtest suite against Zenoh
# ===========================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

ZENOH_PREFIX="${ZENOH_PREFIX:-/opt/zenoh}"
LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/zenoh-libs}"
BUILD_DIR="${SCRIPT_DIR}/build-zenoh"
SOURCE_LWRCL_LIB_DIR="${ROOT_DIR}/lwrcl/build-zenoh/zenoh/lwrcl"
if command -v nproc >/dev/null 2>&1; then
    JOBS=$(nproc)
elif [ "$(uname -s)" = "Darwin" ]; then
    JOBS=$(sysctl -n hw.ncpu)
else
    JOBS=4
fi
ACTION="${1:-all}"

if [ -d "${SOURCE_LWRCL_LIB_DIR}" ]; then
    export LD_LIBRARY_PATH="${SOURCE_LWRCL_LIB_DIR}:${ZENOH_PREFIX}/lib:${LWRCL_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
    export DYLD_LIBRARY_PATH="${SOURCE_LWRCL_LIB_DIR}:${ZENOH_PREFIX}/lib:${LWRCL_PREFIX}/lib:${DYLD_LIBRARY_PATH:-}"
else
    export LD_LIBRARY_PATH="${ZENOH_PREFIX}/lib:${LWRCL_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
    export DYLD_LIBRARY_PATH="${ZENOH_PREFIX}/lib:${LWRCL_PREFIX}/lib:${DYLD_LIBRARY_PATH:-}"
fi

do_build() {
    echo "=== [Zenoh] Configuring tests ==="
    cmake \
        -S "${SCRIPT_DIR}" \
        -B "${BUILD_DIR}" \
        -DCMAKE_BUILD_TYPE=Debug \
        -DDDS_BACKEND=zenoh \
        -DZENOH_PREFIX="${ZENOH_PREFIX}" \
        -DLWRCL_INSTALL_PREFIX="${LWRCL_PREFIX}" \
        -DCMAKE_PREFIX_PATH="${ZENOH_PREFIX}/lib/cmake;${LWRCL_PREFIX}"

    echo "=== [Zenoh] Building tests ==="
    cmake --build "${BUILD_DIR}" -j "${JOBS}"
}

do_run() {
    if [ ! -d "${BUILD_DIR}" ]; then
        echo "Build directory not found – building first..."
        do_build
    fi

    echo "=== [Zenoh] Running tests ==="
    cd "${BUILD_DIR}"
    RESULT=0
    ctest --output-on-failure -j "${CTEST_JOBS:-1}" || RESULT=$?
    echo ""
    if [ $RESULT -eq 0 ]; then
        echo "=== ALL Zenoh TESTS PASSED ==="
    else
        echo "=== SOME Zenoh TESTS FAILED ==="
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
    *)     echo "Usage: $0 [build|run|clean|all]"; exit 1 ;;
esac
