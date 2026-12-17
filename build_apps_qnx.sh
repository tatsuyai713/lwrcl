#!/bin/bash
set -euo pipefail

BACKEND="${1:-}"
ACTION="${2:-}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JOBS="${BUILD_JOBS:-$(( ($(nproc 2>/dev/null || echo 4) + 1) / 2 ))}"

if [ -z "${QNX_TARGET:-}" ] || [ -z "${QNX_HOST:-}" ]; then
    echo "Please source QNX SDP environment (QNX_HOST/QNX_TARGET)."
    exit 1
fi

source "$SCRIPT_DIR/scripts/qnx_paths.sh"
ICEORYX_PREFIX="${QNX_ROOT}/iceoryx"
IDLC_PREFIX="${IDLC_PREFIX:-/opt/cyclonedds}"
HOST_ICEORYX_PREFIX="${HOST_ICEORYX_PREFIX:-/opt/iceoryx}"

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
    VSOMEIP_PREFIX="${VSOMEIP_PREFIX:-${QNX_ROOT}/vsomeip}"
    LWRCL_PREFIX="${QNX_ROOT}/autosar-ap-libs"
    TOOLCHAIN_FILE="${SCRIPT_DIR}/scripts/cmake/qnx_toolchain.cmake"
elif [ "$BACKEND" = "vsomeip" ]; then
    DDS_PREFIX="${QNX_ROOT}/cyclonedds"
    VSOMEIP_PREFIX="${QNX_ROOT}/vsomeip"
    LWRCL_PREFIX="${QNX_ROOT}/vsomeip-libs"
    TOOLCHAIN_FILE="${SCRIPT_DIR}/scripts/cmake/qnx_toolchain.cmake"
else
    echo "Usage: $0 <fastdds|cyclonedds|adaptive-autosar|vsomeip> [install|clean]"
    exit 1
fi

BUILD_DIR="${SCRIPT_DIR}/apps/build_qnx-${BACKEND}"
INSTALL_DIR="${QNX_APPS_INSTALL:-${SCRIPT_DIR}/apps/install}"

if [ "$ACTION" = "clean" ]; then
    rm -rf "$BUILD_DIR"
    echo "Cleaned $BUILD_DIR"
    exit 0
fi

mkdir -p "$INSTALL_DIR"

if [ -d "${IDLC_PREFIX}/lib" ]; then
    export LD_LIBRARY_PATH="${IDLC_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
fi
if [ -d "${HOST_ICEORYX_PREFIX}/lib" ]; then
    export LD_LIBRARY_PATH="${HOST_ICEORYX_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
fi

CMAKE_ARGS=(
    -S "${SCRIPT_DIR}/apps"
    -B "$BUILD_DIR"
    -DCMAKE_BUILD_TYPE="${BUILD_TYPE:-Debug}"
    -DDDS_BACKEND="$BACKEND"
    -DQNX_ARCH="$QNX_ARCH"
    -DPython3_EXECUTABLE="$(command -v python3)"
    -DDDS_PREFIX="${DDS_PREFIX:-}"
    -DLWRCL_INSTALL_PREFIX="$LWRCL_PREFIX"
    -DCMAKE_TOOLCHAIN_FILE="$TOOLCHAIN_FILE"
    -DCMAKE_EXE_LINKER_FLAGS="-Wl,-rpath-link,${LWRCL_PREFIX}/lib -Wl,-rpath-link,${DDS_PREFIX:-$QNX_ROOT/cyclonedds}/lib -Wl,-rpath-link,${ICEORYX_PREFIX}/lib -Wl,-rpath-link,${QNX_ROOT}/vsomeip/lib -Wl,-rpath-link,${QNX_ROOT}/autosar-ap/${QNX_ARCH}/lib"
    -DCMAKE_INSTALL_PREFIX="$INSTALL_DIR"
)

if [ "$BACKEND" = "fastdds" ]; then
    FASTDDSGEN_BIN_DIR=""
    if command -v fastddsgen >/dev/null 2>&1; then
        FASTDDSGEN_BIN_DIR="$(dirname "$(command -v fastddsgen)")"
    elif [ -x "${DDS_PREFIX}/${QNX_ARCH}/usr/bin/fastddsgen" ]; then
        FASTDDSGEN_BIN_DIR="${DDS_PREFIX}/${QNX_ARCH}/usr/bin"
    elif [ -x "${DDS_PREFIX}/bin/fastddsgen" ]; then
        FASTDDSGEN_BIN_DIR="${DDS_PREFIX}/bin"
    elif [ -x "/opt/fast-dds-gen/bin/fastddsgen" ]; then
        FASTDDSGEN_BIN_DIR="/opt/fast-dds-gen/bin"
    elif [ -x "${QNX_ROOT}/fast-dds-gen/bin/fastddsgen" ]; then
        FASTDDSGEN_BIN_DIR="${QNX_ROOT}/fast-dds-gen/bin"
    fi
    if [ -n "${FASTDDSGEN_BIN_DIR}" ]; then
        export PATH="${FASTDDSGEN_BIN_DIR}:${PATH}"
    else
        echo "Error: fastddsgen not found."
        echo "Install Fast-DDS-Gen (e.g. ./scripts/install_fast_dds_gen.sh) and ensure it is on PATH."
        exit 1
    fi
    CMAKE_ARGS+=(
        -DCMAKE_SYSTEM_PREFIX_PATH="${QNX_TARGET}/${QNX_ARCH}/usr"
        -DCMAKE_PREFIX_PATH="${QNX_TARGET}/${QNX_ARCH}/usr"
        -DLWRCL_FASTDDS_INCLUDE_EXTRA="${QNX_ROOT}/fast-dds/usr/include"
        -Dfastcdr_DIR="${DDS_PREFIX}/lib/cmake/fastcdr/"
        -Dfastdds_DIR="${DDS_PREFIX}/share/fastdds/cmake/"
        -Dfoonathan_memory_DIR="${DDS_PREFIX}/lib/foonathan_memory/cmake/"
        -Dtinyxml2_DIR="${DDS_PREFIX}/lib/cmake/tinyxml2/"
    )
elif [ "$BACKEND" = "cyclonedds" ]; then
    CMAKE_ARGS+=(
        -DICEORYX_PREFIX="${ICEORYX_PREFIX}"
        -DCMAKE_PREFIX_PATH="${DDS_PREFIX}/lib/cmake;${ICEORYX_PREFIX}/lib/cmake"
    )
elif [ "$BACKEND" = "vsomeip" ]; then
    CMAKE_ARGS+=(
        -DCMAKE_PREFIX_PATH="${DDS_PREFIX}/lib/cmake"
        -DVSOMEIP_PREFIX="${VSOMEIP_PREFIX}"
    )
elif [ "$BACKEND" = "adaptive-autosar" ]; then
    IDLC_BIN_DIR=""
    if [ -x "${IDLC_PREFIX}/bin/idlc" ]; then
        IDLC_BIN_DIR="${IDLC_PREFIX}/bin"
    elif [ -x "${DDS_PREFIX}/bin/idlc" ]; then
        IDLC_BIN_DIR="${DDS_PREFIX}/bin"
    fi
    if [ -n "${IDLC_BIN_DIR}" ]; then
        export PATH="${AUTOSAR_AP_PREFIX}/bin:${IDLC_BIN_DIR}:${PATH}"
    else
        echo "Warning: idlc not found under ${DDS_PREFIX}/bin or ${IDLC_PREFIX}/bin"
        if [ -d "${AUTOSAR_AP_PREFIX}/bin" ]; then
            export PATH="${AUTOSAR_AP_PREFIX}/bin:${PATH}"
        fi
    fi

    AUTOSAR_EVENT_BINDING="${AUTOSAR_EVENT_BINDING:-auto}"
    AUTOSAR_GEN_DIR="${BUILD_DIR}/autosar"
    AUTOSAR_APP_SOURCE_ROOT="${AUTOSAR_APP_SOURCE_ROOT:-$(qnx_autosar_sources)}"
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
    qnx_autosar_tf_qos "$AUTOSAR_GEN_PROXY_SKELETON_HEADER"

    AUTOSAR_ARXML_GENERATOR_DEFAULT=""
    if [ -f "${AUTOSAR_AP_PREFIX}/tools/arxml_generator/generate_arxml.py" ]; then
        AUTOSAR_ARXML_GENERATOR_DEFAULT="${AUTOSAR_AP_PREFIX}/tools/arxml_generator/generate_arxml.py"
    elif [ -f "/opt/autosar-ap/tools/arxml_generator/generate_arxml.py" ]; then
        AUTOSAR_ARXML_GENERATOR_DEFAULT="/opt/autosar-ap/tools/arxml_generator/generate_arxml.py"
    fi
    AUTOSAR_ARXML_GENERATOR="${AUTOSAR_ARXML_GENERATOR:-${AUTOSAR_ARXML_GENERATOR_DEFAULT}}"
    if [ -n "${AUTOSAR_ARXML_GENERATOR}" ] && [ -f "${AUTOSAR_ARXML_GENERATOR}" ]; then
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
        echo "Warning: ARXML generator not found for adaptive-autosar QNX build; mapping/manifest only."
    fi

    CMAKE_ARGS+=(
        -DAUTOSAR_AP_PREFIX="${AUTOSAR_AP_PREFIX}"
        -DDDS_PREFIX="${DDS_PREFIX}"
        -DVSOMEIP_PREFIX="${VSOMEIP_PREFIX}"
        -DAUTOSAR_GENERATED_PROXY_SKELETON_DIR="${AUTOSAR_GEN_PROXY_SKELETON_DIR}"
        -DICEORYX_PREFIX="${ICEORYX_PREFIX}"
        -DCMAKE_PREFIX_PATH="${AUTOSAR_AP_PREFIX}/lib/cmake/AdaptiveAutosarAP;${DDS_PREFIX}/lib/cmake;${ICEORYX_PREFIX}/lib/cmake"
    )
fi

if [[ "$BACKEND" != fastdds && -x "$IDLC_PREFIX/bin/idlc" ]]; then
    CMAKE_ARGS+=(-DHOST_IDLC="$IDLC_PREFIX/bin/idlc")
fi
qnx_configure
cmake --build "$BUILD_DIR" -j "$JOBS"

if [ "$ACTION" = "install" ]; then
    "${QNX_INSTALL[@]}" cmake --install "$BUILD_DIR" --prefix "$INSTALL_DIR"
    if [ "$BACKEND" = "adaptive-autosar" ]; then
        AUTOSAR_INSTALL_DIR="${LWRCL_PREFIX}/share/lwrcl/autosar"
        "${QNX_INSTALL[@]}" mkdir -p "${AUTOSAR_INSTALL_DIR}"
        "${QNX_INSTALL[@]}" cp "${AUTOSAR_GEN_MAPPING}" "${AUTOSAR_INSTALL_DIR}/lwrcl_autosar_topic_mapping.yaml"
        "${QNX_INSTALL[@]}" cp "${AUTOSAR_GEN_MANIFEST_YAML}" "${AUTOSAR_INSTALL_DIR}/lwrcl_autosar_manifest.yaml"
        if [ -f "${AUTOSAR_GEN_MANIFEST_DDS_YAML}" ]; then
            "${QNX_INSTALL[@]}" cp "${AUTOSAR_GEN_MANIFEST_DDS_YAML}" "${AUTOSAR_INSTALL_DIR}/lwrcl_autosar_manifest_dds.yaml"
        fi
        if [ -f "${AUTOSAR_GEN_MANIFEST_ICEORYX_YAML}" ]; then
            "${QNX_INSTALL[@]}" cp "${AUTOSAR_GEN_MANIFEST_ICEORYX_YAML}" "${AUTOSAR_INSTALL_DIR}/lwrcl_autosar_manifest_iceoryx.yaml"
        fi
        if [ -f "${AUTOSAR_GEN_MANIFEST_VSOMEIP_YAML}" ]; then
            "${QNX_INSTALL[@]}" cp "${AUTOSAR_GEN_MANIFEST_VSOMEIP_YAML}" "${AUTOSAR_INSTALL_DIR}/lwrcl_autosar_manifest_vsomeip.yaml"
        fi
        if [ -f "${AUTOSAR_GEN_ARXML}" ]; then
            "${QNX_INSTALL[@]}" cp "${AUTOSAR_GEN_ARXML}" "${AUTOSAR_INSTALL_DIR}/lwrcl_autosar_manifest.arxml"
        fi
        if [ -f "${AUTOSAR_GEN_PROXY_SKELETON_HEADER}" ]; then
            "${QNX_INSTALL[@]}" mkdir -p "${AUTOSAR_INSTALL_DIR}/generated"
            "${QNX_INSTALL[@]}" cp "${AUTOSAR_GEN_PROXY_SKELETON_HEADER}" "${AUTOSAR_INSTALL_DIR}/generated/lwrcl_autosar_proxy_skeleton.hpp"
        fi
    fi
fi
