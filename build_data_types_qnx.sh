#!/bin/bash
set -euo pipefail

BACKEND="${1:-}"
ACTION="${2:-}"
ORIGINAL_BACKEND="${BACKEND}"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JOBS=$(nproc 2>/dev/null || echo 4)

generate_adaptive_autosar_artifacts_qnx() {
    local manifest_input mapping_input output_dir output_arxml output_mapping output_manifest
    local output_proxy_dir output_proxy_header apps_root mapping_generator_cmd proxy_skeleton_generator_cmd proxy_skeleton_patcher event_binding
    local generator=""
    manifest_input="${AUTOSAR_ARXML_MANIFEST_YAML:-}"
    mapping_input="${AUTOSAR_TOPIC_MAPPING_YAML:-}"
    apps_root="${AUTOSAR_APP_SOURCE_ROOT:-$(qnx_autosar_sources)}"
    event_binding="${AUTOSAR_EVENT_BINDING:-auto}"
    mapping_generator_cmd="${AUTOSAR_COMM_MANIFEST_GENERATOR:-autosar-generate-comm-manifest}"
    proxy_skeleton_generator_cmd="${AUTOSAR_PROXY_SKELETON_GENERATOR:-autosar-generate-proxy-skeleton}"
    output_dir="${BUILD_DIR}/autosar"
    output_arxml="${output_dir}/lwrcl_autosar_manifest.arxml"
    output_mapping="${output_dir}/lwrcl_autosar_topic_mapping.yaml"
    output_manifest="${output_dir}/lwrcl_autosar_manifest.yaml"
    output_proxy_dir="${output_dir}/generated"
    output_proxy_header="${output_proxy_dir}/lwrcl_autosar_proxy_skeleton.hpp"

    mkdir -p "${output_dir}"

    if [ -n "${manifest_input}" ] && [ -f "${manifest_input}" ] && [ -n "${mapping_input}" ] && [ -f "${mapping_input}" ]; then
        cp "${mapping_input}" "${output_mapping}"
        cp "${manifest_input}" "${output_manifest}"
    else
        if ! command -v "${mapping_generator_cmd}" >/dev/null 2>&1; then
            echo "Adaptive AUTOSAR mapping generator command not found: ${mapping_generator_cmd}"
            echo "Install codegen tools from Adaptive-AUTOSAR and ensure PATH contains /opt/autosar-ap/bin."
            exit 1
        fi
                "${mapping_generator_cmd}" \
                    --apps-root "${apps_root}" \
                    --output-mapping "${output_mapping}" \
                    --output-manifest "${output_manifest}" \
                    --event-binding "${event_binding}" \
                    --print-summary
    fi

        if ! command -v "${proxy_skeleton_generator_cmd}" >/dev/null 2>&1; then
            echo "Adaptive AUTOSAR proxy/skeleton generator command not found: ${proxy_skeleton_generator_cmd}"
            echo "Install codegen tools from Adaptive-AUTOSAR and ensure PATH contains /opt/autosar-ap/bin."
            exit 1
        fi
        mkdir -p "${output_proxy_dir}"
        "${proxy_skeleton_generator_cmd}" \
          --mapping "${output_mapping}" \
          --output "${output_proxy_header}" \
          --namespace "autosar_generated" \
          --print-summary
        qnx_autosar_tf_qos "$output_proxy_header"

    if [ "${AUTOSAR_SKIP_ARXML_GEN:-0}" = "1" ]; then
        echo "Skipping ARXML generation (AUTOSAR_SKIP_ARXML_GEN=1)."
        return
    fi

    if [ -n "${AUTOSAR_ARXML_GENERATOR:-}" ] && [ -f "${AUTOSAR_ARXML_GENERATOR}" ]; then
        generator="${AUTOSAR_ARXML_GENERATOR}"
    elif [ -f "${AUTOSAR_AP_PREFIX}/tools/arxml_generator/generate_arxml.py" ]; then
        generator="${AUTOSAR_AP_PREFIX}/tools/arxml_generator/generate_arxml.py"
    elif [ -f "/opt/autosar-ap/tools/arxml_generator/generate_arxml.py" ]; then
        generator="/opt/autosar-ap/tools/arxml_generator/generate_arxml.py"
    fi

    if [ -z "${generator}" ]; then
        echo "ARXML generator not found."
        echo "Set AUTOSAR_ARXML_GENERATOR or install Adaptive AUTOSAR tools under ${AUTOSAR_AP_PREFIX}/tools/arxml_generator."
        exit 1
    fi

    if ! python3 -c "import yaml" >/dev/null 2>&1; then
        echo "python3 module 'yaml' is required for ARXML generation."
        echo "Install it with: python3 -m pip install pyyaml"
        exit 1
    fi

    python3 "${generator}" \
      --input "${output_manifest}" \
      --output "${output_arxml}" \
      --overwrite \
      --print-summary
}

install_adaptive_autosar_artifacts_qnx() {
    local output_dir install_dir
    output_dir="${BUILD_DIR}/autosar"
    install_dir="${LWRCL_PREFIX}/share/lwrcl/autosar"
    "${QNX_INSTALL[@]}" mkdir -p "${install_dir}"

    if [ -f "${output_dir}/lwrcl_autosar_manifest.arxml" ]; then
        "${QNX_INSTALL[@]}" cp "${output_dir}/lwrcl_autosar_manifest.arxml" "${install_dir}/"
    fi
    if [ -f "${output_dir}/lwrcl_autosar_topic_mapping.yaml" ]; then
        "${QNX_INSTALL[@]}" cp "${output_dir}/lwrcl_autosar_topic_mapping.yaml" "${install_dir}/"
    fi
    if [ -f "${output_dir}/lwrcl_autosar_manifest.yaml" ]; then
        "${QNX_INSTALL[@]}" cp "${output_dir}/lwrcl_autosar_manifest.yaml" "${install_dir}/"
    fi
    if [ -f "${output_dir}/generated/lwrcl_autosar_proxy_skeleton.hpp" ]; then
        "${QNX_INSTALL[@]}" mkdir -p "${install_dir}/generated"
        "${QNX_INSTALL[@]}" cp "${output_dir}/generated/lwrcl_autosar_proxy_skeleton.hpp" \
          "${install_dir}/generated/lwrcl_autosar_proxy_skeleton.hpp"
    fi
}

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
    LWRCL_PREFIX="${QNX_ROOT}/autosar-ap-libs"
    TOOLCHAIN_FILE="${SCRIPT_DIR}/scripts/cmake/qnx_toolchain.cmake"
elif [ "$BACKEND" = "vsomeip" ]; then
    # vsomeip: data types are compiled against the standalone CDR library.
    # CycloneDDS is needed ONLY for the host idlc code generator tool.
    # The stub CMake configs at VSOMEIP_PREFIX provide CycloneDDS::ddsc
    # and CycloneDDS-CXX::ddscxx targets pointing to liblwrcl_cdr.a.
    VSOMEIP_PREFIX="${QNX_ROOT}/vsomeip"
    LWRCL_PREFIX="${QNX_ROOT}/vsomeip-libs"
    TOOLCHAIN_FILE="${SCRIPT_DIR}/scripts/cmake/qnx_toolchain.cmake"
    # Override backend to cyclonedds for data type generation pipeline
    BACKEND="cyclonedds"
else
    echo "Usage: $0 <fastdds|cyclonedds|adaptive-autosar|vsomeip> [install|clean]"
    exit 1
fi

BUILD_DIR="${SCRIPT_DIR}/data_types/build_qnx-${ORIGINAL_BACKEND}"

if [ "$ACTION" = "clean" ]; then
    rm -rf "$BUILD_DIR"
    echo "Cleaned $BUILD_DIR"
    exit 0
fi

"${QNX_INSTALL[@]}" mkdir -p "$LWRCL_PREFIX"

if [ -d "${IDLC_PREFIX}/lib" ]; then
    export LD_LIBRARY_PATH="${IDLC_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
fi
if [ -d "${HOST_ICEORYX_PREFIX}/lib" ]; then
    export LD_LIBRARY_PATH="${HOST_ICEORYX_PREFIX}/lib:${LD_LIBRARY_PATH:-}"
fi
if [ "$ORIGINAL_BACKEND" = "adaptive-autosar" ] && [ -d "${AUTOSAR_AP_PREFIX}/bin" ]; then
    export PATH="${AUTOSAR_AP_PREFIX}/bin:${PATH}"
fi

if [ "$ORIGINAL_BACKEND" = "adaptive-autosar" ]; then
    generate_adaptive_autosar_artifacts_qnx
fi

CMAKE_ARGS=(
    -S "${SCRIPT_DIR}/data_types"
    -B "$BUILD_DIR"
    -DCMAKE_BUILD_TYPE="${BUILD_TYPE:-Debug}"
    -DDDS_BACKEND="$BACKEND"
    -DQNX_ARCH="$QNX_ARCH"
    -DDDS_PREFIX="${DDS_PREFIX:-}"
    -DLWRCL_INSTALL_PREFIX="$LWRCL_PREFIX"
    -DCMAKE_TOOLCHAIN_FILE="$TOOLCHAIN_FILE"
    -DCMAKE_INSTALL_PREFIX="$LWRCL_PREFIX"
)

if [ "$BACKEND" = "fastdds" ]; then
    FASTDDSGEN_BIN_DIR=""
    if command -v fastddsgen >/dev/null 2>&1; then
        FASTDDSGEN_BIN_DIR="$(dirname "$(command -v fastddsgen)")"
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
        -DLWRCL_FASTDDS_INCLUDE_EXTRA="${QNX_ROOT}/fast-dds/usr/include"
        -Dfastcdr_DIR="${DDS_PREFIX}/lib/cmake/fastcdr/"
        -Dfastdds_DIR="${DDS_PREFIX}/share/fastdds/cmake/"
        -Dfoonathan_memory_DIR="${DDS_PREFIX}/lib/foonathan_memory/cmake/"
        -Dtinyxml2_DIR="${DDS_PREFIX}/lib/cmake/tinyxml2/"
        -DCMAKE_SYSTEM_PREFIX_PATH="${QNX_TARGET}/${QNX_ARCH}/usr/"
        -DCMAKE_PREFIX_PATH="${QNX_TARGET}/${QNX_ARCH}/usr/"
    )
elif [ "$BACKEND" = "cyclonedds" ] && [ "$ORIGINAL_BACKEND" = "vsomeip" ]; then
    # vsomeip: use CDR stub configs for CycloneDDS targets,
    # but still need host idlc from CycloneDDS for code generation
    IDLC_BIN_DIR=""
    if [ -x "${IDLC_PREFIX}/bin/idlc" ]; then
        IDLC_BIN_DIR="${IDLC_PREFIX}/bin"
    fi
    if [ -n "${IDLC_BIN_DIR}" ]; then
        export PATH="${IDLC_BIN_DIR}:${PATH}"
    else
        echo "Warning: idlc not found under ${IDLC_PREFIX}/bin"
    fi
    CMAKE_ARGS+=(
        -DCMAKE_PREFIX_PATH="${VSOMEIP_PREFIX}/lib/cmake"
        -DCycloneDDS_DIR="${VSOMEIP_PREFIX}/lib/cmake/CycloneDDS"
        -DCycloneDDS-CXX_DIR="${VSOMEIP_PREFIX}/lib/cmake/CycloneDDS-CXX"
    )
elif [ "$BACKEND" = "cyclonedds" ]; then
    IDLC_BIN_DIR=""
    if [ -x "${IDLC_PREFIX}/bin/idlc" ]; then
        IDLC_BIN_DIR="${IDLC_PREFIX}/bin"
    elif [ -x "${DDS_PREFIX}/bin/idlc" ]; then
        IDLC_BIN_DIR="${DDS_PREFIX}/bin"
    fi
    if [ -n "${IDLC_BIN_DIR}" ]; then
        export PATH="${IDLC_BIN_DIR}:${PATH}"
    else
        echo "Warning: idlc not found under ${DDS_PREFIX}/bin or ${IDLC_PREFIX}/bin"
    fi
    CMAKE_ARGS+=(
        -DICEORYX_PREFIX="${ICEORYX_PREFIX}"
        -DCMAKE_PREFIX_PATH="${DDS_PREFIX}/lib/cmake;${ICEORYX_PREFIX}/lib/cmake"
    )
elif [ "$ORIGINAL_BACKEND" = "adaptive-autosar" ]; then
    IDLC_BIN_DIR=""
    if [ -x "${IDLC_PREFIX}/bin/idlc" ]; then
        IDLC_BIN_DIR="${IDLC_PREFIX}/bin"
    elif [ -x "${DDS_PREFIX}/bin/idlc" ]; then
        IDLC_BIN_DIR="${DDS_PREFIX}/bin"
    fi
    if [ -n "${IDLC_BIN_DIR}" ]; then
        export PATH="${IDLC_BIN_DIR}:${PATH}"
    else
        echo "Warning: idlc not found under ${DDS_PREFIX}/bin or ${IDLC_PREFIX}/bin"
    fi
    CMAKE_ARGS+=(
        -DAUTOSAR_AP_PREFIX="${AUTOSAR_AP_PREFIX}"
        -DDDS_PREFIX="${DDS_PREFIX}"
        -DICEORYX_PREFIX="${ICEORYX_PREFIX}"
        -DCMAKE_PREFIX_PATH="${AUTOSAR_AP_PREFIX}/lib/cmake/AdaptiveAutosarAP;${DDS_PREFIX}/lib/cmake;${ICEORYX_PREFIX}/lib/cmake"
    )
fi

qnx_configure
cmake --build "$BUILD_DIR" -j "$JOBS"

if [ "$ACTION" = "install" ]; then
    "${QNX_INSTALL[@]}" cmake --install "$BUILD_DIR" --prefix "$LWRCL_PREFIX"
    if [ "$ORIGINAL_BACKEND" = "adaptive-autosar" ]; then
        install_adaptive_autosar_artifacts_qnx
    fi
fi
