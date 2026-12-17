#!/bin/bash
set -euo pipefail

BACKEND="${1:-}"
ACTION="${2:-}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JOBS=$(nproc 2>/dev/null || echo 4)

if [ -z "${QNX_TARGET:-}" ] || [ -z "${QNX_HOST:-}" ]; then
    echo "Please source QNX SDP environment (QNX_HOST/QNX_TARGET)."
    exit 1
fi

source "$SCRIPT_DIR/scripts/qnx_paths.sh"
ICEORYX_PREFIX="${QNX_ROOT}/iceoryx"
CMAKE_DDS_BACKEND="$BACKEND"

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
    LWRCL_PREFIX="${QNX_ROOT}/autosar-ap-libs"
    TOOLCHAIN_FILE="${SCRIPT_DIR}/scripts/cmake/qnx_toolchain.cmake"
    CMAKE_DDS_BACKEND="adaptive-autosar"
elif [ "$BACKEND" = "vsomeip" ]; then
    VSOMEIP_PREFIX="${QNX_ROOT}/vsomeip"
    LWRCL_PREFIX="${QNX_ROOT}/vsomeip-libs"
    TOOLCHAIN_FILE="${SCRIPT_DIR}/scripts/cmake/qnx_toolchain.cmake"
else
    echo "Usage: $0 <fastdds|cyclonedds|adaptive-autosar|vsomeip> [install|clean]"
    exit 1
fi

BUILD_DIR="${SCRIPT_DIR}/libraries/build_qnx-${BACKEND}"

if [ "$ACTION" = "clean" ]; then
    rm -rf "$BUILD_DIR"
    echo "Cleaned $BUILD_DIR"
    exit 0
fi

"${QNX_INSTALL[@]}" mkdir -p "$LWRCL_PREFIX"


CMAKE_ARGS=(
    -S "${SCRIPT_DIR}/libraries"
    -B "$BUILD_DIR"
    -DCMAKE_BUILD_TYPE=Release
    -DDDS_BACKEND="$CMAKE_DDS_BACKEND"
    -DQNX_ARCH="$QNX_ARCH"
    -DDDS_PREFIX="${DDS_PREFIX:-}"
    -DLWRCL_INSTALL_PREFIX="$LWRCL_PREFIX"
    -DCMAKE_TOOLCHAIN_FILE="$TOOLCHAIN_FILE"
    -DCMAKE_INSTALL_PREFIX="$LWRCL_PREFIX"
    -DYAML_BUILD_SHARED_LIBS=ON
    -DYAML_CPP_INSTALL=ON
    -DYAML_CPP_BUILD_TOOLS=OFF
    -DYAML_CPP_BUILD_TESTS=OFF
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
elif [ "$BACKEND" = "cyclonedds" ] || [ "$BACKEND" = "adaptive-autosar" ]; then
    CMAKE_ARGS+=(
        -DCMAKE_PREFIX_PATH="${DDS_PREFIX}/lib/cmake;${ICEORYX_PREFIX}/lib/cmake"
    )
elif [ "$BACKEND" = "vsomeip" ]; then
    CMAKE_ARGS+=(
        -DVSOMEIP_PREFIX="${VSOMEIP_PREFIX}"
    )
fi

qnx_configure
cmake --build "$BUILD_DIR" -j "$JOBS"

if [ "$ACTION" = "install" ]; then
    "${QNX_INSTALL[@]}" cmake --install "$BUILD_DIR" --prefix "$LWRCL_PREFIX"
    if [ -f "${LWRCL_PREFIX}/include/yaml-cpp/yaml.h" ] && [ -f "${LWRCL_PREFIX}/lib/libyaml-cpp.so" ]; then
        echo "yaml-cpp installed to ${LWRCL_PREFIX}"
    else
        echo "Warning: yaml-cpp installation not detected under ${LWRCL_PREFIX}"
    fi
fi
