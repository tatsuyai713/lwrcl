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
BREW_PREFIX="$(brew --prefix 2>/dev/null || true)"

ensure_dir() {
    local dir="$1"
    if mkdir -p "$dir" 2>/dev/null; then
        return
    fi
    sudo mkdir -p "$dir"
}

copy_file() {
    local src="$1"
    local dst="$2"
    if cp "$src" "$dst" 2>/dev/null; then
        return
    fi
    sudo cp "$src" "$dst"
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

resolve_fastddsgen() {
    local configured="${FASTDDS_GEN_BIN:-${FASTDDS_GEN_PREFIX:-}}"
    local candidate

    if [ -n "${configured}" ]; then
        if [ -x "${configured}" ] && [ ! -d "${configured}" ]; then
            printf '%s\n' "${configured}"
            return 0
        fi
        if [ -x "${configured}/bin/fastddsgen" ]; then
            printf '%s\n' "${configured}/bin/fastddsgen"
            return 0
        fi
    fi

    for candidate in /opt/fast-dds-gen/bin/fastddsgen
    do
        if [ -x "${candidate}" ]; then
            printf '%s\n' "${candidate}"
            return 0
        fi
    done

    if command -v fastddsgen >/dev/null 2>&1; then
        command -v fastddsgen
        return 0
    fi

    return 1
}

if [ "$BACKEND" = "native" ]; then
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/native-libs}"
    DDS_PREFIX="$LWRCL_PREFIX"
elif [ "$BACKEND" = "fastdds" ]; then
    DDS_PREFIX="${DDS_PREFIX:-/opt/fast-dds}"
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/fast-dds-libs}"
elif [ "$BACKEND" = "cyclonedds" ]; then
    DDS_PREFIX="${DDS_PREFIX:-/opt/cyclonedds}"
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/cyclonedds-libs}"
elif [ "$BACKEND" = "rtidds" ]; then
    : "${NDDSHOME:?Source an RTI rtisetenv script before building rtidds}"
    : "${CONNEXTDDS_ARCH:?Source an RTI rtisetenv script before building rtidds}"
    DDS_PREFIX="${NDDSHOME}"
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/rtidds-libs}"
elif [ "$BACKEND" = "vsomeip" ]; then
    DDS_PREFIX="${DDS_PREFIX:-/opt/cyclonedds}"
    VSOMEIP_PREFIX="${VSOMEIP_PREFIX:-/opt/vsomeip}"
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/vsomeip-libs}"
elif [ "$BACKEND" = "zenoh" ]; then
    DDS_PREFIX="${DDS_PREFIX:-/opt/cyclonedds}"
    ZENOH_PREFIX="${ZENOH_PREFIX:-/opt/zenoh}"
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/zenoh-libs}"
elif [ "$BACKEND" = "adaptive-autosar" ]; then
    AUTOSAR_AP_PREFIX="${AUTOSAR_AP_PREFIX:-/opt/autosar-ap}"
    DDS_PREFIX="${DDS_PREFIX:-/opt/cyclonedds}"
    VSOMEIP_PREFIX="${VSOMEIP_PREFIX:-/opt/vsomeip}"
    LWRCL_PREFIX="${LWRCL_PREFIX:-/opt/autosar-ap-libs}"
    AUTOSAR_APP_SOURCE_ROOT="${AUTOSAR_APP_SOURCE_ROOT:-${SCRIPT_DIR}/apps}"
else
    echo "Usage: $0 <native|fastdds|cyclonedds|rtidds|vsomeip|zenoh|adaptive-autosar> [install|clean]"
    exit 1
fi

BUILD_DIR="${SCRIPT_DIR}/apps/build-${BACKEND}"
INSTALL_DIR="${APPS_INSTALL_DIR:-${SCRIPT_DIR}/apps/install-${BACKEND}}"

if [ "$ACTION" = "clean" ]; then
    rm -rf "$BUILD_DIR"
    echo "Cleaned $BUILD_DIR"
    exit 0
fi

mkdir -p "$INSTALL_DIR"

export LD_LIBRARY_PATH="${DDS_PREFIX}/lib:${LWRCL_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
export DYLD_LIBRARY_PATH="${DDS_PREFIX}/lib:${LWRCL_PREFIX}/lib:${DYLD_LIBRARY_PATH:-}"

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
    -S "${SCRIPT_DIR}/apps"
    -B "$BUILD_DIR"
    -DCMAKE_BUILD_TYPE=Debug
    -DDDS_BACKEND="$BACKEND"
    -DLWRCL_NATIVE_IPC="${LWRCL_NATIVE_IPC:-OFF}"
    -DCMAKE_INSTALL_PREFIX="$INSTALL_DIR"
    -DLWRCL_INSTALL_PREFIX="$LWRCL_PREFIX"
)

EXTRA_CMAKE_PREFIX_PATH=""
append_extra_cmake_prefix() {
    local prefix="$1"
    if [ -n "${prefix}" ] && [ -d "${prefix}" ]; then
        if [ -n "${EXTRA_CMAKE_PREFIX_PATH}" ]; then
            EXTRA_CMAKE_PREFIX_PATH="${EXTRA_CMAKE_PREFIX_PATH};${prefix}"
        else
            EXTRA_CMAKE_PREFIX_PATH="${prefix}"
        fi
    fi
}

if [ "$(uname -s)" = "Darwin" ]; then
    if command -v brew >/dev/null 2>&1; then
        append_extra_cmake_prefix "$(brew --prefix 2>/dev/null || true)"
        append_extra_cmake_prefix "$(brew --prefix opencv 2>/dev/null || true)"
    fi
    CMAKE_ARGS+=(
        -DCMAKE_MACOSX_RPATH=ON
        -DCMAKE_INSTALL_RPATH="${INSTALL_DIR}/lib;${LWRCL_PREFIX}/lib;${DDS_PREFIX:-}/lib;${VSOMEIP_PREFIX:-}/lib;${AUTOSAR_AP_PREFIX:-}/lib"
    )
fi

if [ "$BACKEND" = "fastdds" ]; then
    FASTDDSGEN_EXECUTABLE="$(resolve_fastddsgen || true)"
    if [ -z "${FASTDDSGEN_EXECUTABLE}" ]; then
        echo "fastddsgen not found. Install Fast DDS Gen or set FASTDDS_GEN_PREFIX to its install prefix, or FASTDDS_GEN_BIN to the fastddsgen executable."
        echo "Checked: ${FASTDDS_GEN_PREFIX:-/opt/fast-dds-gen}/bin/fastddsgen, /opt/fast-dds-gen/bin/fastddsgen, and PATH."
        exit 1
    fi
    export PATH="$(dirname "${FASTDDSGEN_EXECUTABLE}"):${DDS_PREFIX}/bin:${PATH}"
    echo "Using fastddsgen: ${FASTDDSGEN_EXECUTABLE}"
    CMAKE_ARGS+=(
        -DCMAKE_SYSTEM_PREFIX_PATH="$LWRCL_PREFIX"
        -DCMAKE_PREFIX_PATH="$LWRCL_PREFIX${EXTRA_CMAKE_PREFIX_PATH:+;${EXTRA_CMAKE_PREFIX_PATH}}"
        -DDDS_PREFIX="$DDS_PREFIX"
        -Dfastcdr_DIR="${DDS_PREFIX}/lib/cmake/fastcdr/"
        -Dfastdds_DIR="${DDS_PREFIX}/share/fastdds/cmake/"
        -Dfoonathan_memory_DIR="${DDS_PREFIX}/lib/foonathan_memory/cmake/"
        -Dtinyxml2_DIR="${DDS_PREFIX}/lib/cmake/tinyxml2/"
        -Dyaml-cpp_DIR="${LWRCL_PREFIX}/lib/cmake/yaml-cpp/"
    )
elif [ "$BACKEND" = "cyclonedds" ]; then
    export PATH="${DDS_PREFIX}/bin:${PATH}"
    CMAKE_ARGS+=(
        -DDDS_PREFIX="$DDS_PREFIX"
        -DICEORYX_PREFIX="$ICEORYX_PREFIX"
        -DCMAKE_PREFIX_PATH="${DDS_PREFIX}/lib/cmake${EXTRA_CMAKE_PREFIX_PATH:+;${EXTRA_CMAKE_PREFIX_PATH}}"
    )
elif [ "$BACKEND" = "rtidds" ]; then
    export LD_LIBRARY_PATH="${NDDSHOME}/lib/${CONNEXTDDS_ARCH}:${LWRCL_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
    CMAKE_ARGS+=(
        -DNDDSHOME="${NDDSHOME}"
        -DCONNEXTDDS_ARCH="${CONNEXTDDS_ARCH}"
    )
elif [ "$BACKEND" = "vsomeip" ]; then
    export PATH="${DDS_PREFIX}/bin:${PATH}"
    export LD_LIBRARY_PATH="${VSOMEIP_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
    export DYLD_LIBRARY_PATH="${VSOMEIP_PREFIX}/lib:${DYLD_LIBRARY_PATH:-}"
    CMAKE_ARGS+=(
        -DDDS_PREFIX="$DDS_PREFIX"
        -DCMAKE_PREFIX_PATH="${DDS_PREFIX}/lib/cmake${EXTRA_CMAKE_PREFIX_PATH:+;${EXTRA_CMAKE_PREFIX_PATH}}"
        -DVSOMEIP_PREFIX="${VSOMEIP_PREFIX}"
    )
elif [ "$BACKEND" = "zenoh" ]; then
    export PATH="${DDS_PREFIX}/bin:${PATH}"
    export LD_LIBRARY_PATH="${ZENOH_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
    export DYLD_LIBRARY_PATH="${ZENOH_PREFIX}/lib:${DYLD_LIBRARY_PATH:-}"
    CMAKE_ARGS+=(
        -DDDS_PREFIX="$DDS_PREFIX"
        -DCMAKE_PREFIX_PATH="${ZENOH_PREFIX}/lib/cmake;${DDS_PREFIX}/lib/cmake${EXTRA_CMAKE_PREFIX_PATH:+;${EXTRA_CMAKE_PREFIX_PATH}}"
        -DZENOH_PREFIX="${ZENOH_PREFIX}"
    )
elif [ "$BACKEND" = "adaptive-autosar" ]; then
    export PATH="${AUTOSAR_AP_PREFIX}/bin:${DDS_PREFIX}/bin:${PATH}"
    export LD_LIBRARY_PATH="${AUTOSAR_AP_PREFIX}/lib:${DDS_PREFIX}/lib:${VSOMEIP_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
    export DYLD_LIBRARY_PATH="${AUTOSAR_AP_PREFIX}/lib:${DDS_PREFIX}/lib:${VSOMEIP_PREFIX}/lib:${DYLD_LIBRARY_PATH:-}"
    AUTOSAR_EVENT_BINDING="${AUTOSAR_EVENT_BINDING:-auto}"
    AUTOSAR_GEN_DIR="${BUILD_DIR}/autosar"
    AUTOSAR_GEN_MAPPING="${AUTOSAR_GEN_DIR}/lwrcl_autosar_topic_mapping.yaml"
    AUTOSAR_GEN_MANIFEST_YAML="${AUTOSAR_GEN_DIR}/lwrcl_autosar_manifest.yaml"
    AUTOSAR_GEN_MANIFEST_DDS_YAML="${AUTOSAR_GEN_DIR}/lwrcl_autosar_manifest_dds.yaml"
    AUTOSAR_GEN_MANIFEST_ICEORYX_YAML="${AUTOSAR_GEN_DIR}/lwrcl_autosar_manifest_iceoryx.yaml"
    AUTOSAR_GEN_MANIFEST_VSOMEIP_YAML="${AUTOSAR_GEN_DIR}/lwrcl_autosar_manifest_vsomeip.yaml"
    AUTOSAR_GEN_ARXML="${AUTOSAR_GEN_DIR}/lwrcl_autosar_manifest.arxml"
    AUTOSAR_GEN_PROXY_SKELETON_DIR="${AUTOSAR_GEN_DIR}/generated"
    AUTOSAR_GEN_PROXY_SKELETON_HEADER="${AUTOSAR_GEN_PROXY_SKELETON_DIR}/lwrcl_autosar_proxy_skeleton.hpp"
    AUTOSAR_MAPPING_GENERATOR_CMD="${AUTOSAR_COMM_MANIFEST_GENERATOR:-autosar-generate-comm-manifest}"
    AUTOSAR_PROXY_SKELETON_GENERATOR_CMD="${AUTOSAR_PROXY_SKELETON_GENERATOR:-autosar-generate-proxy-skeleton}"
    AUTOSAR_GENERATE_BINDING_PROFILES="${AUTOSAR_GENERATE_BINDING_PROFILES:-1}"

    mkdir -p "${AUTOSAR_GEN_DIR}"
    if ! command -v "${AUTOSAR_MAPPING_GENERATOR_CMD}" >/dev/null 2>&1; then
        echo "Adaptive AUTOSAR mapping generator command not found: ${AUTOSAR_MAPPING_GENERATOR_CMD}"
        echo "Install codegen tools from Adaptive-AUTOSAR and ensure PATH contains /opt/autosar-ap/bin."
        exit 1
    fi
    AUTOSAR_MAPPING_GENERATOR_HELP="$("${AUTOSAR_MAPPING_GENERATOR_CMD}" --help 2>&1 || true)"
    AUTOSAR_SUPPORTS_ICEORYX_BINDING=0
    if printf "%s\n" "${AUTOSAR_MAPPING_GENERATOR_HELP}" | grep -Eq "(^|[^[:alnum:]_])iceoryx([^[:alnum:]_]|$)"; then
        AUTOSAR_SUPPORTS_ICEORYX_BINDING=1
    fi
    "${AUTOSAR_MAPPING_GENERATOR_CMD}" \
      --apps-root "${AUTOSAR_APP_SOURCE_ROOT}" \
      --output-mapping "${AUTOSAR_GEN_MAPPING}" \
      --output-manifest "${AUTOSAR_GEN_MANIFEST_YAML}" \
      --event-binding "${AUTOSAR_EVENT_BINDING}" \
      --print-summary
    if [ "${AUTOSAR_GENERATE_BINDING_PROFILES}" = "1" ]; then
        rm -f "${AUTOSAR_GEN_MANIFEST_DDS_YAML}" \
              "${AUTOSAR_GEN_MANIFEST_ICEORYX_YAML}" \
              "${AUTOSAR_GEN_MANIFEST_VSOMEIP_YAML}"
        "${AUTOSAR_MAPPING_GENERATOR_CMD}" \
          --apps-root "${AUTOSAR_APP_SOURCE_ROOT}" \
          --output-mapping "${AUTOSAR_GEN_DIR}/lwrcl_autosar_topic_mapping_dds.yaml" \
          --output-manifest "${AUTOSAR_GEN_MANIFEST_DDS_YAML}" \
          --event-binding "dds"
        if [ "${AUTOSAR_SUPPORTS_ICEORYX_BINDING}" = "1" ]; then
            "${AUTOSAR_MAPPING_GENERATOR_CMD}" \
              --apps-root "${AUTOSAR_APP_SOURCE_ROOT}" \
              --output-mapping "${AUTOSAR_GEN_DIR}/lwrcl_autosar_topic_mapping_iceoryx.yaml" \
              --output-manifest "${AUTOSAR_GEN_MANIFEST_ICEORYX_YAML}" \
              --event-binding "iceoryx"
        else
            echo "Warning: ${AUTOSAR_MAPPING_GENERATOR_CMD} does not support 'iceoryx' event binding."
            echo "Update Adaptive-AUTOSAR codegen tools or set AUTOSAR_COMM_MANIFEST_GENERATOR to an iceoryx-capable command."
            rm -f "${AUTOSAR_GEN_MANIFEST_ICEORYX_YAML}"
        fi
        "${AUTOSAR_MAPPING_GENERATOR_CMD}" \
          --apps-root "${AUTOSAR_APP_SOURCE_ROOT}" \
          --output-mapping "${AUTOSAR_GEN_DIR}/lwrcl_autosar_topic_mapping_vsomeip.yaml" \
          --output-manifest "${AUTOSAR_GEN_MANIFEST_VSOMEIP_YAML}" \
          --event-binding "vsomeip"
    fi
    if ! command -v "${AUTOSAR_PROXY_SKELETON_GENERATOR_CMD}" >/dev/null 2>&1; then
        echo "Adaptive AUTOSAR proxy/skeleton generator command not found: ${AUTOSAR_PROXY_SKELETON_GENERATOR_CMD}"
        echo "Install codegen tools from Adaptive-AUTOSAR and ensure PATH contains /opt/autosar-ap/bin."
        exit 1
    fi
    "${AUTOSAR_PROXY_SKELETON_GENERATOR_CMD}" \
      --mapping "${AUTOSAR_GEN_MAPPING}" \
      --output "${AUTOSAR_GEN_PROXY_SKELETON_HEADER}" \
      --namespace "autosar_generated" \
      --print-summary
    # No post-generation patch required; modern generator includes runtime-name handling.

    AUTOSAR_ARXML_GENERATOR="${AUTOSAR_ARXML_GENERATOR:-${AUTOSAR_AP_PREFIX}/tools/arxml_generator/generate_arxml.py}"
    if [ -f "${AUTOSAR_ARXML_GENERATOR}" ]; then
        if ! python3 -c "import yaml" >/dev/null 2>&1; then
            echo "python3 module 'yaml' is required for ARXML generation."
            echo "Install it with: python3 -m pip install pyyaml"
            exit 1
        fi
        python3 "${AUTOSAR_ARXML_GENERATOR}" \
          --input "${AUTOSAR_GEN_MANIFEST_YAML}" \
          --output "${AUTOSAR_GEN_ARXML}" \
          --overwrite \
          --print-summary
    else
        echo "Warning: ARXML generator not found at ${AUTOSAR_ARXML_GENERATOR}; mapping/manifest only."
    fi

    CMAKE_ARGS+=(
        -DAUTOSAR_AP_PREFIX="${AUTOSAR_AP_PREFIX}"
        -DLWRCL_INSTALL_PREFIX="$LWRCL_PREFIX"
        -DDDS_PREFIX="${DDS_PREFIX}"
        -DVSOMEIP_PREFIX="${VSOMEIP_PREFIX}"
        -DAUTOSAR_GENERATED_PROXY_SKELETON_DIR="${AUTOSAR_GEN_PROXY_SKELETON_DIR}"
        -DCMAKE_PREFIX_PATH="${AUTOSAR_AP_PREFIX}/lib/cmake/AdaptiveAutosarAP;${DDS_PREFIX}/lib/cmake${EXTRA_CMAKE_PREFIX_PATH:+;${EXTRA_CMAKE_PREFIX_PATH}}"
    )
fi

cmake "${CMAKE_ARGS[@]}"
cmake --build "$BUILD_DIR" -j "$JOBS"

if [ "$ACTION" = "install" ]; then
    cmake_install "$BUILD_DIR" "$INSTALL_DIR"
    if [ "$BACKEND" = "adaptive-autosar" ]; then
        AUTOSAR_INSTALL_DIR="${LWRCL_PREFIX}/share/lwrcl/autosar"
        ensure_dir "${AUTOSAR_INSTALL_DIR}"
        copy_file "${AUTOSAR_GEN_MAPPING}" "${AUTOSAR_INSTALL_DIR}/lwrcl_autosar_topic_mapping.yaml"
        copy_file "${AUTOSAR_GEN_MANIFEST_YAML}" "${AUTOSAR_INSTALL_DIR}/lwrcl_autosar_manifest.yaml"
        if [ -f "${AUTOSAR_GEN_MANIFEST_DDS_YAML}" ]; then
            copy_file "${AUTOSAR_GEN_MANIFEST_DDS_YAML}" "${AUTOSAR_INSTALL_DIR}/lwrcl_autosar_manifest_dds.yaml"
        fi
        if [ -f "${AUTOSAR_GEN_MANIFEST_ICEORYX_YAML}" ]; then
            copy_file "${AUTOSAR_GEN_MANIFEST_ICEORYX_YAML}" "${AUTOSAR_INSTALL_DIR}/lwrcl_autosar_manifest_iceoryx.yaml"
        fi
        if [ -f "${AUTOSAR_GEN_MANIFEST_VSOMEIP_YAML}" ]; then
            copy_file "${AUTOSAR_GEN_MANIFEST_VSOMEIP_YAML}" "${AUTOSAR_INSTALL_DIR}/lwrcl_autosar_manifest_vsomeip.yaml"
        fi
        if [ -f "${AUTOSAR_GEN_ARXML}" ]; then
            copy_file "${AUTOSAR_GEN_ARXML}" "${AUTOSAR_INSTALL_DIR}/lwrcl_autosar_manifest.arxml"
        fi
        if [ -f "${AUTOSAR_GEN_PROXY_SKELETON_HEADER}" ]; then
            ensure_dir "${AUTOSAR_INSTALL_DIR}/generated"
            copy_file "${AUTOSAR_GEN_PROXY_SKELETON_HEADER}" "${AUTOSAR_INSTALL_DIR}/generated/lwrcl_autosar_proxy_skeleton.hpp"
        fi
    fi
fi
