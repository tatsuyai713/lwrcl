#!/bin/bash
set -euo pipefail

BACKEND="${1:-}"
ACTION="${2:-}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_nproc="$(nproc 2>/dev/null || echo 4)"
_mem_kb="$(grep -i MemAvailable /proc/meminfo 2>/dev/null | awk '{print $2}' || echo 0)"
_mem_jobs=$(( _mem_kb / 1572864 ))   # ~1.5 GB per C++ compilation job
[[ "${_mem_jobs}" -lt 1 ]] && _mem_jobs=1
JOBS=$(( _nproc < _mem_jobs ? _nproc : _mem_jobs ))
[[ "${JOBS}" -lt 1 ]] && JOBS=1

if [ -z "${QNX_TARGET:-}" ] || [ -z "${QNX_HOST:-}" ]; then
    echo "Please source QNX SDP environment (QNX_HOST/QNX_TARGET)."
    exit 1
fi

source "$SCRIPT_DIR/scripts/qnx_paths.sh"
ICEORYX_PREFIX="${QNX_ROOT}/iceoryx"

if [ "$BACKEND" = "fastdds" ]; then
    DDS_PREFIX="${QNX_ROOT}/fast-dds/${QNX_ARCH}/usr"
    LWRCL_PREFIX="${QNX_ROOT}/fast-dds-libs"
    TOOLCHAIN_FILE="${SCRIPT_DIR}/scripts/cmake/qnx_aarch64le.cmake"
    if [[ "$QNX_ARCH" == x86_64 ]]; then
        TOOLCHAIN_FILE="$SCRIPT_DIR/scripts/cmake/qnx_toolchain.cmake"
    fi
elif [ "$BACKEND" = "cyclonedds" ]; then
    DDS_PREFIX="${QNX_ROOT}/cyclonedds"
    LWRCL_PREFIX="${QNX_ROOT}/cyclonedds-libs"
    TOOLCHAIN_FILE="${SCRIPT_DIR}/scripts/cmake/qnx_toolchain.cmake"
elif [ "$BACKEND" = "adaptive-autosar" ]; then
    DDS_PREFIX="${QNX_ROOT}/cyclonedds"
    AUTOSAR_AP_PREFIX="${QNX_ROOT}/autosar-ap/${QNX_ARCH}"
    LWRCL_PREFIX="${QNX_ROOT}/autosar-ap-libs"
    TOOLCHAIN_FILE="${SCRIPT_DIR}/scripts/cmake/qnx_toolchain.cmake"
elif [ "$BACKEND" = "vsomeip" ]; then
    VSOMEIP_PREFIX="${QNX_ROOT}/vsomeip"
    LWRCL_PREFIX="${QNX_ROOT}/vsomeip-libs"
    TOOLCHAIN_FILE="${SCRIPT_DIR}/scripts/cmake/qnx_toolchain.cmake"
else
    echo "Usage: $0 <fastdds|cyclonedds|adaptive-autosar|vsomeip> [install|clean]"
    exit 1
fi

BUILD_DIR="${SCRIPT_DIR}/lwrcl/build_qnx-${BACKEND}"

if [ "$ACTION" = "clean" ]; then
    rm -rf "$BUILD_DIR"
    echo "Cleaned $BUILD_DIR"
    exit 0
fi

"${QNX_INSTALL[@]}" mkdir -p "$LWRCL_PREFIX"


CMAKE_ARGS=(
    -S "${SCRIPT_DIR}/lwrcl"
    -B "$BUILD_DIR"
    -DCMAKE_BUILD_TYPE="${BUILD_TYPE:-Debug}"
    -DDDS_BACKEND="$BACKEND"
    -DQNX_ARCH="$QNX_ARCH"
    -DDDS_PREFIX="${DDS_PREFIX:-}"
    -DLWRCL_INSTALL_PREFIX="$LWRCL_PREFIX"
    -DCMAKE_TOOLCHAIN_FILE="$TOOLCHAIN_FILE"
    -DCMAKE_EXE_LINKER_FLAGS="-Wl,-rpath-link,${LWRCL_PREFIX}/lib -Wl,-rpath-link,${DDS_PREFIX:-$QNX_ROOT/cyclonedds}/lib -Wl,-rpath-link,${ICEORYX_PREFIX}/lib -Wl,-rpath-link,${QNX_ROOT}/vsomeip/lib -Wl,-rpath-link,${QNX_ROOT}/autosar-ap/${QNX_ARCH}/lib"
    -DCMAKE_INSTALL_PREFIX="$LWRCL_PREFIX"
)

if [ "$BACKEND" = "fastdds" ]; then
    CMAKE_ARGS+=(
        -DLWRCL_FASTDDS_INCLUDE_EXTRA="${QNX_ROOT}/fast-dds/usr/include"
        -Dfastcdr_DIR="${DDS_PREFIX}/lib/cmake/fastcdr/"
        -Dfastdds_DIR="${DDS_PREFIX}/share/fastdds/cmake/"
        -Dfoonathan_memory_DIR="${DDS_PREFIX}/lib/foonathan_memory/cmake/"
        -Dtinyxml2_DIR="${DDS_PREFIX}/lib/cmake/tinyxml2/"
        -DCMAKE_SYSTEM_PREFIX_PATH="${QNX_TARGET}/${QNX_ARCH}/usr/"
        -DCMAKE_PREFIX_PATH="${QNX_TARGET}/${QNX_ARCH}/usr/"
    )
elif [ "$BACKEND" = "cyclonedds" ]; then
    CMAKE_ARGS+=(
        -DICEORYX_PREFIX="${ICEORYX_PREFIX}"
        -DCMAKE_PREFIX_PATH="${DDS_PREFIX}/lib/cmake;${ICEORYX_PREFIX}/lib/cmake"
    )
elif [ "$BACKEND" = "adaptive-autosar" ]; then
    CMAKE_ARGS+=(
        -DAUTOSAR_AP_PREFIX="${AUTOSAR_AP_PREFIX}"
        -DDDS_PREFIX="${DDS_PREFIX}"
        -DICEORYX_PREFIX="${ICEORYX_PREFIX}"
        -DCMAKE_FIND_ROOT_PATH="${QNX_TARGET}/${QNX_ARCH}/usr;${QNX_TARGET}/usr"
        -DCMAKE_SYSTEM_PREFIX_PATH="${QNX_TARGET}/${QNX_ARCH}/usr/"
        -DCMAKE_PREFIX_PATH="${AUTOSAR_AP_PREFIX}/lib/cmake/AdaptiveAutosarAP;${DDS_PREFIX}/lib/cmake;${ICEORYX_PREFIX}/lib/cmake;${QNX_TARGET}/${QNX_ARCH}/usr/"
        -DCMAKE_SHARED_LINKER_FLAGS="-L${QNX_TARGET}/${QNX_ARCH}/usr/lib -Wl,-rpath,${QNX_TARGET}/${QNX_ARCH}/usr/lib"
    )
elif [ "$BACKEND" = "vsomeip" ]; then
    CMAKE_ARGS+=(
        -DVSOMEIP_PREFIX="${VSOMEIP_PREFIX}"
    )
fi

# Ensure pkg-config will search the target sysroot first so FindOpenSSL and
# other pkg-config based finds pick target libs instead of host libs.
export PKG_CONFIG_LIBDIR="${QNX_TARGET}/${QNX_ARCH}/usr/lib/pkgconfig:${QNX_TARGET}/usr/lib/pkgconfig:${PKG_CONFIG_LIBDIR:-}"
export PKG_CONFIG_SYSROOT_DIR="${QNX_TARGET}/${QNX_ARCH}"

qnx_configure
cmake --build "$BUILD_DIR" -j "$JOBS"


if [ "$ACTION" = "install" ]; then
    "${QNX_INSTALL[@]}" cmake --install "$BUILD_DIR" --prefix "$LWRCL_PREFIX"
    if [ "$BACKEND" = "fastdds" ]; then
        "${QNX_INSTALL[@]}" cp "${SCRIPT_DIR}/lwrcl/fastdds/lwrcl/fastdds.xml" "$DDS_PREFIX/" 2>/dev/null || true
    fi
fi
