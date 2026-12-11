#!/usr/bin/env bash
# ===========================================================================
# install_zenoh.sh – Build & install zenoh-c + zenoh-cpp + standalone CDR
#                    (without CycloneDDS runtime dependency)
# ===========================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

ZENOH_C_COMMIT="${ZENOH_C_COMMIT:-b8df2bb0bca17c14cf2a7b4813199af9f92f101a}"
ZENOH_CPP_COMMIT="${ZENOH_CPP_COMMIT:-1e343e61b92a73af3bc247c178214bcc1042c34c}"
CYCLONEDDS_CXX_TAG="${CYCLONEDDS_CXX_TAG:-11.1.0}"
INSTALL_PREFIX="${ZENOH_PREFIX:-/opt/zenoh}"
BUILD_DIR="${TMPDIR:-/tmp}/zenoh_build"
SKIP_SYSTEM_DEPS="${SKIP_SYSTEM_DEPS:-OFF}"
FORCE_REINSTALL="${FORCE_REINSTALL:-OFF}"

if command -v nproc >/dev/null 2>&1; then
  JOBS=$(nproc)
elif [[ "$(uname -s)" == "Darwin" ]]; then
  JOBS=$(sysctl -n hw.ncpu)
else
  JOBS=4
fi

while [[ $# -gt 0 ]]; do
  case "$1" in
    --prefix)
      INSTALL_PREFIX="$2"; shift 2 ;;
    --build-dir)
      BUILD_DIR="$2"; shift 2 ;;
    --skip-system-deps)
      SKIP_SYSTEM_DEPS="ON"; shift ;;
    --force)
      FORCE_REINSTALL="ON"; shift ;;
    -h|--help)
      echo "Usage: $0 [--prefix DIR] [--build-dir DIR] [--skip-system-deps] [--force]"
      exit 0 ;;
    *)
      echo "[ERROR] Unknown option: $1" >&2
      exit 1 ;;
  esac
done

if [[ "${FORCE_REINSTALL}" != "ON" ]] \
   && [[ -f "${INSTALL_PREFIX}/include/zenoh.hxx" ]] \
   && { [[ -f "${INSTALL_PREFIX}/lib/libzenohc.so" ]] || [[ -f "${INSTALL_PREFIX}/lib/libzenohc.dylib" ]]; } \
   && [[ -f "${INSTALL_PREFIX}/lib/liblwrcl_cdr.a" ]]; then
  echo "[INFO] zenoh-c + zenoh-cpp + CDR already installed at ${INSTALL_PREFIX}. Skipping (use --force to reinstall)."
  exit 0
fi

SUDO=""
if [[ "${EUID}" -ne 0 ]]; then
  if command -v sudo >/dev/null 2>&1; then
    SUDO="sudo"
  else
    echo "[ERROR] Please run as root or install sudo." >&2
    exit 1
  fi
fi

# Ensure cargo/rustc is in PATH if installed in $HOME/.cargo
if [[ -d "${HOME}/.cargo/bin" ]]; then
  export PATH="${HOME}/.cargo/bin:${PATH}"
fi

if ! command -v cargo >/dev/null 2>&1; then
  echo "[ERROR] cargo/rustc not found. Install Rust toolchain (https://rustup.rs) first." >&2
  exit 1
fi

if [[ "${SKIP_SYSTEM_DEPS}" != "ON" ]]; then
  if command -v apt-get >/dev/null 2>&1; then
    ${SUDO} apt-get update
    ${SUDO} apt-get install -y --no-install-recommends build-essential cmake git pkg-config
  fi
fi

# Ensure install prefix exists and is writable during build
if mkdir -p "${INSTALL_PREFIX}" 2>/dev/null; then
  :
else
  ${SUDO} mkdir -p "${INSTALL_PREFIX}"
  ${SUDO} chown -R "$(id -u):$(id -g)" "${INSTALL_PREFIX}"
fi

rm -rf "${BUILD_DIR}"
mkdir -p "${BUILD_DIR}"
cd "${BUILD_DIR}"

# ---------------------------------------------------------------------------
# 1. Build & install zenoh-c
# ---------------------------------------------------------------------------
echo "=== Cloning & building zenoh-c (${ZENOH_C_COMMIT}) ==="
git clone https://github.com/eclipse-zenoh/zenoh-c.git zenoh-c
cd zenoh-c
git checkout "${ZENOH_C_COMMIT}"

cmake -S . -B build \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="${INSTALL_PREFIX}" \
  -DZENOHC_BUILD_WITH_UNSTABLE_API=TRUE \
  -DZENOHC_CARGO_FLAGS="--features=shared-memory zenoh/transport_serial"
cmake --build build --target install -j "${JOBS}"

# ---------------------------------------------------------------------------
# 2. Build & install zenoh-cpp
# ---------------------------------------------------------------------------
echo "=== Cloning & building zenoh-cpp (${ZENOH_CPP_COMMIT}) ==="
cd "${BUILD_DIR}"
git clone https://github.com/eclipse-zenoh/zenoh-cpp.git zenoh-cpp
cd zenoh-cpp
git checkout "${ZENOH_CPP_COMMIT}"

cmake -S . -B build \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="${INSTALL_PREFIX}" \
  -DCMAKE_PREFIX_PATH="${INSTALL_PREFIX}" \
  -DZENOHCXX_ZENOHC=OFF
cmake --build build --target install -j "${JOBS}"

# ---------------------------------------------------------------------------
# 3. Extract & build standalone CDR library (lwrcl_cdr) from cyclonedds-cxx
# ---------------------------------------------------------------------------
echo "=== Building standalone CDR library (cyclonedds-cxx ${CYCLONEDDS_CXX_TAG}) ==="
cd "${BUILD_DIR}"
git clone --depth 1 --branch "${CYCLONEDDS_CXX_TAG}" https://github.com/eclipse-cyclonedds/cyclonedds-cxx.git cyclonedds-cxx
cd cyclonedds-cxx

CDR_SRC_BASE="src/ddscxx"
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

CDR_BUILD_DIR="${BUILD_DIR}/cdr_build"
mkdir -p "${CDR_BUILD_DIR}"
cat > "${CDR_BUILD_DIR}/CMakeLists.txt" << CDR_CMAKE
cmake_minimum_required(VERSION 3.14)
project(lwrcl_cdr LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CDR_SRC_DIR "${BUILD_DIR}/cyclonedds-cxx/${CDR_CPP}")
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
  -DCMAKE_POSITION_INDEPENDENT_CODE=ON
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

rm -rf "${BUILD_DIR}"

echo ""
echo "=== zenoh-c + zenoh-cpp + CDR installation complete ==="
echo "  Install prefix: ${INSTALL_PREFIX}"
echo "  Headers:        ${INSTALL_PREFIX}/include/zenoh.hxx"
echo "  Libraries:      ${INSTALL_PREFIX}/lib/libzenohc.so, ${INSTALL_PREFIX}/lib/liblwrcl_cdr.a"
