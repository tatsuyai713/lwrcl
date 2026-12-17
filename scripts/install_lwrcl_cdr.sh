#!/usr/bin/env bash
# ===========================================================================
# install_lwrcl_cdr.sh - Build & install the standalone CDR library
#                        (liblwrcl_cdr.a) extracted from cyclonedds-cxx,
#                        plus stub CycloneDDS CMake configs so that the
#                        CycloneDDS data type generator pipeline links
#                        against it without a DDS runtime.
#
# Used by the zenoh backend. Extra CMake arguments after "--" are passed to
# the CDR library build, e.g. an Android NDK toolchain:
#
#   ./scripts/install_lwrcl_cdr.sh --prefix /path/to/prefix -- \
#       -DCMAKE_TOOLCHAIN_FILE=$NDK/build/cmake/android.toolchain.cmake \
#       -DANDROID_ABI=arm64-v8a -DANDROID_PLATFORM=android-31
# ===========================================================================
set -euo pipefail

CYCLONEDDS_CXX_TAG="${CYCLONEDDS_CXX_TAG:-11.1.0}"
CYCLONEDDS_CXX_SRC="${CYCLONEDDS_CXX_SRC:-}"
INSTALL_PREFIX=""
BUILD_DIR="${TMPDIR:-/tmp}/lwrcl_cdr_build"
EXTRA_CMAKE_ARGS=()
HEADERS_ONLY=0

if command -v nproc >/dev/null 2>&1; then
  JOBS="${JOBS:-$(nproc)}"
elif [[ "$(uname -s)" == "Darwin" ]]; then
  JOBS="${JOBS:-$(sysctl -n hw.ncpu)}"
else
  JOBS="${JOBS:-4}"
fi

usage() {
  cat <<EOF
Usage: $(basename "$0") --prefix <path> [OPTIONS] [-- <extra cmake args>]

Options:
  --prefix <path>       Install prefix (required)
  --build-dir <path>    Scratch build directory (default: ${BUILD_DIR})
  --tag <version>       cyclonedds-cxx tag to clone (default: ${CYCLONEDDS_CXX_TAG})
  --headers-only        Stage headers for an external build (e.g. Zephyr)
  --src <path>          Use an existing cyclonedds-cxx checkout instead of cloning
  --jobs <N>            Parallel build jobs (default: ${JOBS})
  -h, --help            Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --prefix) INSTALL_PREFIX="$2"; shift 2 ;;
    --build-dir) BUILD_DIR="$2"; shift 2 ;;
    --tag) CYCLONEDDS_CXX_TAG="$2"; shift 2 ;;
    --headers-only) HEADERS_ONLY=1; shift ;;
    --src) CYCLONEDDS_CXX_SRC="$2"; shift 2 ;;
    --jobs) JOBS="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    --) shift; EXTRA_CMAKE_ARGS=("$@"); break ;;
    *) echo "[ERROR] Unknown option: $1" >&2; usage >&2; exit 1 ;;
  esac
done

if [[ -z "${INSTALL_PREFIX}" ]]; then
  echo "[ERROR] --prefix is required" >&2
  exit 1
fi

mkdir -p "${INSTALL_PREFIX}" "${BUILD_DIR}"
INSTALL_PREFIX="$(cd "${INSTALL_PREFIX}" && pwd)"
BUILD_DIR="$(cd "${BUILD_DIR}" && pwd)"

if [[ -n "${CYCLONEDDS_CXX_SRC}" ]]; then
  CXX_SRC="$(cd "${CYCLONEDDS_CXX_SRC}" && pwd)"
else
  CXX_SRC="${BUILD_DIR}/cyclonedds-cxx"
  if [[ ! -d "${CXX_SRC}/src/ddscxx" ]]; then
    rm -rf "${CXX_SRC}"
    git clone --depth 1 --branch "${CYCLONEDDS_CXX_TAG}" \
      https://github.com/eclipse-cyclonedds/cyclonedds-cxx.git "${CXX_SRC}"
  fi
fi
if [[ ! -d "${CXX_SRC}/src/ddscxx/include/org/eclipse/cyclonedds/core/cdr" ]]; then
  echo "[ERROR] ${CXX_SRC} does not look like a cyclonedds-cxx source tree" >&2
  exit 1
fi

echo "=== Building standalone CDR library (lwrcl_cdr) from ${CXX_SRC} ==="

CDR_SRC_BASE="${CXX_SRC}/src/ddscxx"
CDR_INC="${CDR_SRC_BASE}/include"
CDR_CPP="${CDR_SRC_BASE}/src/org/eclipse/cyclonedds/core/cdr"

mkdir -p "${INSTALL_PREFIX}/include/org/eclipse/cyclonedds/core/cdr"
cp "${CDR_INC}"/org/eclipse/cyclonedds/core/cdr/*.hpp "${INSTALL_PREFIX}/include/org/eclipse/cyclonedds/core/cdr/"
if [[ -f "${CDR_INC}/org/eclipse/cyclonedds/core/type_helpers.hpp" ]]; then
  cp "${CDR_INC}/org/eclipse/cyclonedds/core/type_helpers.hpp" "${INSTALL_PREFIX}/include/org/eclipse/cyclonedds/core/type_helpers.hpp"
fi
if [[ -f "${CDR_INC}/org/eclipse/cyclonedds/util/ostream_operators.hpp" ]]; then
  mkdir -p "${INSTALL_PREFIX}/include/org/eclipse/cyclonedds/util"
  cp "${CDR_INC}/org/eclipse/cyclonedds/util/ostream_operators.hpp" "${INSTALL_PREFIX}/include/org/eclipse/cyclonedds/util/ostream_operators.hpp"
fi

CDR_STREAM_HDR="${INSTALL_PREFIX}/include/org/eclipse/cyclonedds/core/cdr/cdr_stream.hpp"
if ! grep -q '<cstring>' "${CDR_STREAM_HDR}" 2>/dev/null; then
  if [[ "$(uname -s)" == "Darwin" ]]; then
    sed -i '' 's|#include <cassert>|#include <cassert>\
#include <cstring>|' "${CDR_STREAM_HDR}"
  else
    sed -i 's|#include <cassert>|#include <cassert>\n#include <cstring>|' "${CDR_STREAM_HDR}"
  fi
fi

mkdir -p "${INSTALL_PREFIX}/include/dds/ddsrt"
cat > "${INSTALL_PREFIX}/include/dds/features.hpp" << 'FEATURES_HPP'
#ifndef __OMG_DDS_DDSCXX_FEATURES_HPP__
#define __OMG_DDS_DDSCXX_FEATURES_HPP__

#define DDSCXX_HAS_TYPELIB 1
#define DDSCXX_HAS_TOPIC_DISCOVERY 1
/* #undef DDSCXX_USE_BOOST */
#define DDSCXX_HAS_QOS_PROVIDER 1

#endif /* __OMG_DDS_DDSCXX_FEATURES_HPP__ */
FEATURES_HPP

cat > "${INSTALL_PREFIX}/include/dds/ddsrt/endian.h" << 'ENDIAN_H'
#ifndef DDSRT_ENDIAN_H
#define DDSRT_ENDIAN_H

#define DDSRT_LITTLE_ENDIAN 1234
#define DDSRT_BIG_ENDIAN    4321

#if defined(__BYTE_ORDER__) && defined(__ORDER_BIG_ENDIAN__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
#define DDSRT_ENDIAN DDSRT_BIG_ENDIAN
#elif defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__) && (__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__)
#define DDSRT_ENDIAN DDSRT_LITTLE_ENDIAN
#else
#define DDSRT_ENDIAN DDSRT_LITTLE_ENDIAN
#endif

#endif
ENDIAN_H

mkdir -p "${INSTALL_PREFIX}/include/dds/core"
cat > "${INSTALL_PREFIX}/include/dds/core/macros.hpp" << 'MACROS_HPP'
#ifndef OMG_DDS_CORE_MACROS_HPP_
#define OMG_DDS_CORE_MACROS_HPP_

#define OMG_DDS_API
#define DDSCXX_WARNING_MSVC_OFF(x)
#define DDSCXX_WARNING_MSVC_ON(x)

#endif
MACROS_HPP

cat > "${INSTALL_PREFIX}/include/dds/dds.hpp" << 'DDS_HPP'
#ifndef OMG_DDS_DDS_HPP_
#define OMG_DDS_DDS_HPP_

#include "dds/core/macros.hpp"
#include "dds/topic/TopicTraits.hpp"

#endif
DDS_HPP

mkdir -p "${INSTALL_PREFIX}/include/dds/topic"
cat > "${INSTALL_PREFIX}/include/dds/topic/TopicTraits.hpp" << 'TOPIC_TRAITS_HPP'
#ifndef OMG_DDS_TOPIC_TOPIC_TRAITS_HPP_
#define OMG_DDS_TOPIC_TOPIC_TRAITS_HPP_

#include <string>
#include <cstdint>
#include <cstddef>

#include "org/eclipse/cyclonedds/core/cdr/basic_cdr_ser.hpp"
#include "org/eclipse/cyclonedds/core/cdr/cdr_enums.hpp"
#include "dds/features.hpp"

namespace org { namespace eclipse { namespace cyclonedds { namespace topic {

using core::cdr::extensibility;
using core::cdr::encoding_version;
using core::cdr::allowable_encodings_t;

template <class TOPIC> class TopicTraits {
public:
    static constexpr bool isKeyless() { return false; }
    static constexpr bool defaultToXCDR2Encoding() { return false; }
    static constexpr const char* getTypeName() { return ""; }
    static constexpr size_t getSampleSize() { return sizeof(TOPIC); }
    static constexpr bool isSelfContained() { return true; }
    static constexpr bool isConstantSerializedSize() { return false; }
    static constexpr allowable_encodings_t allowableEncodings() { return 0xFFFFFFFFu; }
    static constexpr extensibility getExtensibility() { return extensibility::ext_final; }
#ifdef DDSCXX_HAS_TYPELIB
    // Placeholders specialized by idlc-generated code. The blobs hold the
    // XTypes type information that lwrcl uses to compute ROS 2 type hashes.
    static constexpr unsigned int type_map_blob_sz() { return static_cast<unsigned int>(-1); }
    static constexpr unsigned int type_info_blob_sz() { return static_cast<unsigned int>(-1); }
    static inline const uint8_t * type_map_blob() { return nullptr; }
    static inline const uint8_t * type_info_blob() { return nullptr; }
#endif
};

} } } }

namespace dds { namespace topic {

template <typename T>
struct is_topic_type { enum { value = 0 }; };

template <typename T>
struct topic_type_support { };

template <typename T>
struct topic_type_name {
    static std::string value() { return "Undefined"; }
};

} }

#define REGISTER_TOPIC_TYPE(TOPIC_TYPE) \
    namespace dds { namespace topic { \
    template<> struct is_topic_type<TOPIC_TYPE> { \
        enum { value = 1 }; \
    }; } }

#endif
TOPIC_TRAITS_HPP

mkdir -p "${INSTALL_PREFIX}/include/org/eclipse/cyclonedds/topic"
cat > "${INSTALL_PREFIX}/include/org/eclipse/cyclonedds/topic/datatopic.hpp" << 'DATATOPIC_HPP'
#ifndef CYCLONEDDS_TOPIC_DATATOPIC_HPP_
#define CYCLONEDDS_TOPIC_DATATOPIC_HPP_

#define DDSCXX_IMPL_TYPE(T)

#endif
DATATOPIC_HPP

cat > "${INSTALL_PREFIX}/include/org/eclipse/cyclonedds/topic/TopicTraits.hpp" << 'ORG_TOPIC_TRAITS_HPP'
#ifndef CYCLONEDDS_TOPIC_TOPIC_TRAITS_HPP_
#define CYCLONEDDS_TOPIC_TOPIC_TRAITS_HPP_

#include "dds/topic/TopicTraits.hpp"

#endif
ORG_TOPIC_TRAITS_HPP

if [[ "${HEADERS_ONLY:-0}" == 1 ]]; then exit 0; fi

CDR_BUILD_DIR="${BUILD_DIR}/cdr_build"
rm -rf "${CDR_BUILD_DIR}"
mkdir -p "${CDR_BUILD_DIR}"
cat > "${CDR_BUILD_DIR}/CMakeLists.txt" << CDR_CMAKE
cmake_minimum_required(VERSION 3.14)
project(lwrcl_cdr LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CDR_SRC_DIR "${CDR_CPP}")
file(GLOB CDR_SOURCES "\${CDR_SRC_DIR}/*.cpp")
list(FILTER CDR_SOURCES EXCLUDE REGEX "fragchain\\.cpp")
add_library(lwrcl_cdr STATIC \${CDR_SOURCES})

target_include_directories(lwrcl_cdr PUBLIC
    ${INSTALL_PREFIX}/include
)

install(TARGETS lwrcl_cdr
        ARCHIVE DESTINATION lib)
CDR_CMAKE

cmake -S "${CDR_BUILD_DIR}" -B "${CDR_BUILD_DIR}/out" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="${INSTALL_PREFIX}" \
  -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
  ${EXTRA_CMAKE_ARGS[@]+"${EXTRA_CMAKE_ARGS[@]}"}
cmake --build "${CDR_BUILD_DIR}/out" --target install -j "${JOBS}"

mkdir -p "${INSTALL_PREFIX}/lib/cmake/CycloneDDS"
cat > "${INSTALL_PREFIX}/lib/cmake/CycloneDDS/CycloneDDSConfig.cmake" << 'CYCLONE_CFG'
if(TARGET CycloneDDS::ddsc)
    return()
endif()
get_filename_component(_CDR_PREFIX "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
add_library(CycloneDDS::ddsc STATIC IMPORTED GLOBAL)
set_target_properties(CycloneDDS::ddsc PROPERTIES
    IMPORTED_LOCATION "${_CDR_PREFIX}/lib/liblwrcl_cdr.a"
    INTERFACE_INCLUDE_DIRECTORIES "${_CDR_PREFIX}/include"
)
foreach(_comp ${CycloneDDS_FIND_COMPONENTS})
    set(CycloneDDS_${_comp}_FOUND TRUE)
endforeach()
set(CycloneDDS_FOUND TRUE)
unset(_CDR_PREFIX)
CYCLONE_CFG

cat > "${INSTALL_PREFIX}/lib/cmake/CycloneDDS/CycloneDDSConfigVersion.cmake" << CYCLONE_VER
set(PACKAGE_VERSION "${CYCLONEDDS_CXX_TAG}")
set(PACKAGE_VERSION_COMPATIBLE TRUE)
set(PACKAGE_VERSION_EXACT FALSE)
CYCLONE_VER

mkdir -p "${INSTALL_PREFIX}/lib/cmake/CycloneDDS-CXX"
cat > "${INSTALL_PREFIX}/lib/cmake/CycloneDDS-CXX/CycloneDDS-CXXConfig.cmake" << 'CYCLONECXX_CFG'
if(TARGET CycloneDDS-CXX::ddscxx)
    return()
endif()
get_filename_component(_CDR_PREFIX "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
add_library(CycloneDDS-CXX::ddscxx STATIC IMPORTED GLOBAL)
set_target_properties(CycloneDDS-CXX::ddscxx PROPERTIES
    IMPORTED_LOCATION "${_CDR_PREFIX}/lib/liblwrcl_cdr.a"
    INTERFACE_INCLUDE_DIRECTORIES "${_CDR_PREFIX}/include"
)
set(CycloneDDS-CXX_FOUND TRUE)
unset(_CDR_PREFIX)
CYCLONECXX_CFG

cat > "${INSTALL_PREFIX}/lib/cmake/CycloneDDS-CXX/CycloneDDS-CXXConfigVersion.cmake" << CYCLONECXX_VER
set(PACKAGE_VERSION "${CYCLONEDDS_CXX_TAG}")
set(PACKAGE_VERSION_COMPATIBLE TRUE)
set(PACKAGE_VERSION_EXACT FALSE)
CYCLONECXX_VER


echo "[OK] lwrcl_cdr installed to ${INSTALL_PREFIX} (lib/liblwrcl_cdr.a, lib/cmake/CycloneDDS*)"
