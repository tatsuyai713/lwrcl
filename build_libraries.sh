#!/bin/bash
set -euo pipefail

BACKEND="${1:-}"
ACTION="${2:-}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if command -v nproc >/dev/null 2>&1; then
    JOBS=$(nproc)
elif [ "$(uname -s)" = "Darwin" ]; then
    JOBS=$(sysctl -n hw.ncpu)
else
    JOBS=4
fi
JOBS="${CMAKE_BUILD_PARALLEL_LEVEL:-$JOBS}"
if [ "$BACKEND" = native ]; then
    if [ "$ACTION" = clean ]; then exit 0; fi
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/native-libs}"
    if [[ ! -d "$LWRCL_PREFIX" ]]; then
        mkdir -p "$LWRCL_PREFIX" 2>/dev/null || sudo install -d -o "$(id -u)" -g "$(id -g)" "$LWRCL_PREFIX"
    fi
    if [[ ! -w "$LWRCL_PREFIX" ]]; then
        echo "Set LWRCL_PREFIX to a writable Native installation directory" >&2
        exit 1
    fi
    exec "$SCRIPT_DIR/scripts/install_lwrcl_cdr.sh" --prefix "$LWRCL_PREFIX" --jobs "$JOBS"
fi
CMAKE_DDS_BACKEND="$BACKEND"
BREW_PREFIX="$(brew --prefix 2>/dev/null || true)"

ensure_dir() {
    local dir="$1"
    if mkdir -p "$dir" 2>/dev/null; then
        return
    fi
    sudo mkdir -p "$dir"
}

cmake_install() {
    local build_dir="$1"
    local prefix="$2"
    if [ -w "$prefix" ]; then
        cmake --install "$build_dir" --prefix "$prefix"
    else
        sudo cmake --install "$build_dir" --prefix "$prefix"
    fi
}

if [ "$BACKEND" = "fastdds" ]; then
    DDS_PREFIX="${DDS_PREFIX:-/opt/fast-dds}"
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/fast-dds-libs}"
elif [ "$BACKEND" = "cyclonedds" ]; then
    DDS_PREFIX="${DDS_PREFIX:-/opt/cyclonedds}"
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/cyclonedds-libs}"
elif [ "$BACKEND" = "rtidds" ]; then
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/rtidds-libs}"
elif [ "$BACKEND" = "adaptive-autosar" ]; then
    DDS_PREFIX="${DDS_PREFIX:-/opt/cyclonedds}"
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/autosar-ap-libs}"
    CMAKE_DDS_BACKEND="adaptive-autosar"
elif [ "$BACKEND" = "vsomeip" ]; then
    VSOMEIP_PREFIX="${VSOMEIP_PREFIX:-/opt/vsomeip}"
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/vsomeip-libs}"
elif [ "$BACKEND" = "zenoh" ]; then
    ZENOH_PREFIX="${ZENOH_PREFIX:-/opt/zenoh}"
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/zenoh-libs}"
else
    echo "Usage: $0 <native|fastdds|cyclonedds|rtidds|adaptive-autosar|vsomeip|zenoh> [install|clean]"
    exit 1
fi

BUILD_DIR="${SCRIPT_DIR}/libraries/build-${BACKEND}"

if [ "$ACTION" = "clean" ]; then
    rm -rf "$BUILD_DIR"
    echo "Cleaned $BUILD_DIR"
    exit 0
fi

ensure_dir "$LWRCL_PREFIX"

if [ -n "${DDS_PREFIX:-}" ]; then
    export LD_LIBRARY_PATH="${DDS_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
    export DYLD_LIBRARY_PATH="${DDS_PREFIX}/lib:${DYLD_LIBRARY_PATH:-}"
fi
if [ -n "${VSOMEIP_PREFIX:-}" ]; then
    export DYLD_LIBRARY_PATH="${VSOMEIP_PREFIX}/lib:${DYLD_LIBRARY_PATH:-}"
fi
if [ -n "${BREW_PREFIX}" ]; then
    export PATH="${BREW_PREFIX}/opt/bison/bin:${BREW_PREFIX}/opt/flex/bin:${PATH}"
fi

CMAKE_ARGS=(
    -S "${SCRIPT_DIR}/libraries"
    -B "$BUILD_DIR"
    -DCMAKE_BUILD_TYPE=Release
    -DDDS_BACKEND="$CMAKE_DDS_BACKEND"
    -DCMAKE_INSTALL_PREFIX="$LWRCL_PREFIX"
    -DYAML_BUILD_SHARED_LIBS=ON
    -DYAML_CPP_INSTALL=ON
    -DYAML_CPP_BUILD_TOOLS=OFF
    -DYAML_CPP_BUILD_TESTS=OFF
)

if [ "$(uname -s)" = "Darwin" ]; then
    CMAKE_ARGS+=(
        -DCMAKE_MACOSX_RPATH=ON
        -DCMAKE_INSTALL_RPATH="${LWRCL_PREFIX}/lib;${DDS_PREFIX:-}/lib;${VSOMEIP_PREFIX:-}/lib"
    )
fi

if [ "$BACKEND" = "fastdds" ]; then
    CMAKE_ARGS+=(
        -DCMAKE_SYSTEM_PREFIX_PATH="$DDS_PREFIX"
        -DCMAKE_PREFIX_PATH="$DDS_PREFIX"
        -Dfastcdr_DIR="${DDS_PREFIX}/lib/cmake/fastcdr/"
        -Dfastdds_DIR="${DDS_PREFIX}/share/fastdds/cmake/"
        -Dfoonathan_memory_DIR="${DDS_PREFIX}/lib/foonathan_memory/cmake/"
        -Dtinyxml2_DIR="${DDS_PREFIX}/lib/cmake/tinyxml2/"
    )
elif [ "$BACKEND" = "cyclonedds" ] || [ "$BACKEND" = "adaptive-autosar" ]; then
    export PATH="${DDS_PREFIX}/bin:${PATH}"
    CMAKE_ARGS+=(
        -DCMAKE_PREFIX_PATH="${DDS_PREFIX}/lib/cmake"
    )
elif [ "$BACKEND" = "vsomeip" ]; then
    CMAKE_ARGS+=(
        -DVSOMEIP_PREFIX="${VSOMEIP_PREFIX}"
    )
elif [ "$BACKEND" = "zenoh" ]; then
    CMAKE_ARGS+=(
        -DZENOH_PREFIX="${ZENOH_PREFIX}"
    )
fi

cmake "${CMAKE_ARGS[@]}"
cmake --build "$BUILD_DIR" -j "$JOBS"

if [ "$ACTION" = "install" ]; then
    cmake_install "$BUILD_DIR" "$LWRCL_PREFIX"
fi
