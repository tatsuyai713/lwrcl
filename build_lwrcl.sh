#!/bin/bash
set -euo pipefail

BACKEND="${1:-}"
ACTION=""
PROFILE="${LWRCL_PROFILE:-all}"
EXPORT_SRC=OFF
usage() {
    echo "Usage: $0 <native|fastdds|cyclonedds|rtidds|vsomeip|zenoh|adaptive-autosar> [install|clean] [--profile light|basic|standard|extended|all] [--src]"
}
if [[ "$BACKEND" == --help || "$BACKEND" == -h ]]; then usage; exit 0; fi
if [[ $# -gt 0 ]]; then shift; fi
while [[ $# -gt 0 ]]; do
    case "$1" in
        install|clean) ACTION="$1" ;;
        ""|build) ;;
        --profile) [[ $# -ge 2 ]] || { usage >&2; exit 1; }; shift; PROFILE="$1" ;;
        --profile=*) PROFILE="${1#*=}" ;;
        --src) EXPORT_SRC=ON ;;
        *) usage >&2; exit 1 ;;
    esac
    shift
done
case "$PROFILE" in
    light|basic|standard|extended|all) ;;
    *) usage >&2; exit 1 ;;
esac

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if command -v nproc >/dev/null 2>&1; then
    JOBS=$(nproc)
elif [ "$(uname -s)" = "Darwin" ]; then
    JOBS=$(sysctl -n hw.ncpu)
else
    JOBS=4
fi
JOBS="${CMAKE_BUILD_PARALLEL_LEVEL:-$JOBS}"
BUILD_DIR="$SCRIPT_DIR/lwrcl/build-$BACKEND"
if [[ "$PROFILE" != all ]]; then BUILD_DIR+="-$PROFILE"; fi
PROFILE_ARGS=(-DLWRCL_PROFILE="$PROFILE" -DLWRCL_COMPACT_RELEASE="${LWRCL_COMPACT_RELEASE:-OFF}"
              -DCMAKE_EXPORT_COMPILE_COMMANDS="$EXPORT_SRC")

build_runtime() {
    cmake --build "$BUILD_DIR" -j "$JOBS"
    if [[ "$EXPORT_SRC" == ON ]]; then
        python3 "$SCRIPT_DIR/scripts/export_lwrcl_sources.py" "$BUILD_DIR"
    fi
}

BREW_PREFIX="$(brew --prefix 2>/dev/null || true)"

ensure_dir() {
    local dir="$1"
    if mkdir -p "$dir" 2>/dev/null; then
        return
    fi
    sudo mkdir -p "$dir"
}

copy_file_optional() {
    local src="$1"
    local dst="$2"
    if cp "$src" "$dst" 2>/dev/null; then
        return
    fi
    sudo cp "$src" "$dst" 2>/dev/null || true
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

if [ "$BACKEND" = native ]; then
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/native-libs}"
    if [ "$ACTION" = clean ]; then rm -rf "$BUILD_DIR"; exit 0; fi
    cmake "${PROFILE_ARGS[@]}" -S "$SCRIPT_DIR/lwrcl/native" -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-Release}" \
        -DLWRCL_INSTALL_PREFIX="$LWRCL_PREFIX" -DNATIVE_TESTS="${NATIVE_TESTS:-OFF}"
    build_runtime
    if [ "$ACTION" = install ]; then cmake_install "$BUILD_DIR" "$LWRCL_PREFIX"; fi
    exit 0
fi

# Check if BUILD_FFI is set (default OFF)
BUILD_FFI_OPTION="${BUILD_FFI:-OFF}"

if [ "$BACKEND" = "fastdds" ]; then
    DDS_PREFIX="${DDS_PREFIX:-/opt/fast-dds}"
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/fast-dds-libs}"
elif [ "$BACKEND" = "cyclonedds" ]; then
    DDS_PREFIX="${DDS_PREFIX:-/opt/cyclonedds}"
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/cyclonedds-libs}"
elif [ "$BACKEND" = "rtidds" ]; then
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/rtidds-libs}"
elif [ "$BACKEND" = "vsomeip" ]; then
    VSOMEIP_PREFIX="${VSOMEIP_PREFIX:-/opt/vsomeip}"
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/vsomeip-libs}"
elif [ "$BACKEND" = "zenoh" ]; then
    ZENOH_PREFIX="${ZENOH_PREFIX:-/opt/zenoh}"
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/zenoh-libs}"
elif [ "$BACKEND" = "adaptive-autosar" ]; then
    AUTOSAR_AP_PREFIX="${AUTOSAR_AP_PREFIX:-/opt/autosar-ap}"
    DDS_PREFIX="${DDS_PREFIX:-/opt/cyclonedds}"
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/autosar-ap-libs}"
else
    usage >&2
    exit 1
fi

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

# Add iceoryx libraries if present (used by CycloneDDS SHM/zero-copy)
ICEORYX_PREFIX="${ICEORYX_PREFIX:-/opt/iceoryx}"
if [ -d "${ICEORYX_PREFIX}/lib" ]; then
    export LD_LIBRARY_PATH="${ICEORYX_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
    export DYLD_LIBRARY_PATH="${ICEORYX_PREFIX}/lib:${DYLD_LIBRARY_PATH:-}"
fi
if [ -n "${BREW_PREFIX}" ]; then
    export PATH="${BREW_PREFIX}/opt/bison/bin:${BREW_PREFIX}/opt/flex/bin:${PATH}"
fi

CMAKE_ARGS=(
    -S "${SCRIPT_DIR}/lwrcl"
    -B "$BUILD_DIR"
    -DCMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE:-Release}
    -DDDS_BACKEND="$BACKEND"
    -DCMAKE_INSTALL_PREFIX="$LWRCL_PREFIX"
    -DLWRCL_INSTALL_PREFIX="$LWRCL_PREFIX"
    -DBUILD_FFI="$BUILD_FFI_OPTION"
)

if [ "$(uname -s)" = "Darwin" ]; then
    CMAKE_ARGS+=(
        -DCMAKE_MACOSX_RPATH=ON
        -DCMAKE_INSTALL_RPATH="${LWRCL_PREFIX}/lib;${DDS_PREFIX:-}/lib;${VSOMEIP_PREFIX:-}/lib;${AUTOSAR_AP_PREFIX:-}/lib"
    )
fi

if [ "$BACKEND" = "fastdds" ]; then
    CMAKE_ARGS+=(
        -DCMAKE_SYSTEM_PREFIX_PATH="$DDS_PREFIX"
        -DCMAKE_PREFIX_PATH="$DDS_PREFIX"
        -DDDS_PREFIX="$DDS_PREFIX"
        -Dfastcdr_DIR="${DDS_PREFIX}/lib/cmake/fastcdr/"
        -Dfastdds_DIR="${DDS_PREFIX}/share/fastdds/cmake/"
        -Dfoonathan_memory_DIR="${DDS_PREFIX}/lib/foonathan_memory/cmake/"
        -Dtinyxml2_DIR="${DDS_PREFIX}/lib/cmake/tinyxml2/"
    )
elif [ "$BACKEND" = "cyclonedds" ]; then
    export PATH="${DDS_PREFIX}/bin:${PATH}"
    CMAKE_ARGS+=(
        -DDDS_PREFIX="$DDS_PREFIX"
        -DICEORYX_PREFIX="$ICEORYX_PREFIX"
        -DCMAKE_PREFIX_PATH="${DDS_PREFIX}/lib/cmake"
    )
elif [ "$BACKEND" = "vsomeip" ]; then
    export LD_LIBRARY_PATH="${VSOMEIP_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
    export DYLD_LIBRARY_PATH="${VSOMEIP_PREFIX}/lib:${DYLD_LIBRARY_PATH:-}"
    CMAKE_ARGS+=(
        -DDDS_PREFIX="${DDS_PREFIX:-/opt/cyclonedds}"
        -DVSOMEIP_PREFIX="${VSOMEIP_PREFIX}"
    )
elif [ "$BACKEND" = "zenoh" ]; then
    export LD_LIBRARY_PATH="${ZENOH_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
    export DYLD_LIBRARY_PATH="${ZENOH_PREFIX}/lib:${DYLD_LIBRARY_PATH:-}"
    CMAKE_ARGS+=(
        -DZENOH_PREFIX="${ZENOH_PREFIX}"
        -DCMAKE_PREFIX_PATH="${ZENOH_PREFIX}/lib/cmake"
    )
elif [ "$BACKEND" = "adaptive-autosar" ]; then
    export LD_LIBRARY_PATH="${AUTOSAR_AP_PREFIX}/lib:${DDS_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
    export DYLD_LIBRARY_PATH="${AUTOSAR_AP_PREFIX}/lib:${DDS_PREFIX}/lib:${DYLD_LIBRARY_PATH:-}"
    export PATH="${DDS_PREFIX}/bin:${PATH}"
    CMAKE_ARGS+=(
        -DAUTOSAR_AP_PREFIX="${AUTOSAR_AP_PREFIX}"
        -DDDS_PREFIX="${DDS_PREFIX}"
        -DCMAKE_PREFIX_PATH="${AUTOSAR_AP_PREFIX}/lib/cmake/AdaptiveAutosarAP;${DDS_PREFIX}/lib/cmake"
    )
fi

cmake "${CMAKE_ARGS[@]}" "${PROFILE_ARGS[@]}"
build_runtime

if [ "$ACTION" = "install" ]; then
    cmake_install "$BUILD_DIR" "$LWRCL_PREFIX"
    if [ "$BACKEND" = "fastdds" ]; then
        copy_file_optional "${SCRIPT_DIR}/lwrcl/fastdds/lwrcl/fastdds.xml" "$DDS_PREFIX/"
    fi
fi
