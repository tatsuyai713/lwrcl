#!/usr/bin/env bash
# ===========================================================================
# install_vsomeip.sh – Build and install vsomeip (SOME/IP) + CDR library
# ===========================================================================
# This script installs:
#   1. vsomeip (SOME/IP transport)
#   2. CDR serialization library extracted from cyclonedds-cxx (no DDS runtime)
#   3. Stub CMake configs so CycloneDDS find_package() resolves to the CDR lib
#
# Dependencies: Boost >= 1.66, cmake, g++ with C++17 support
# ===========================================================================
set -euo pipefail

VSOMEIP_TAG="3.8.0"
CYCLONEDDS_CXX_TAG="11.1.0"
INSTALL_PREFIX="/opt/vsomeip"
BUILD_DIR="${HOME}/build-vsomeip"
if command -v nproc >/dev/null 2>&1; then
  _nproc="$(nproc)"
elif [[ "$(uname -s)" == "Darwin" ]]; then
  _nproc="$(sysctl -n hw.ncpu)"
else
  _nproc=4
fi
if [[ -r /proc/meminfo ]]; then
  _mem_kb="$(grep -i MemAvailable /proc/meminfo 2>/dev/null | awk '{print $2}' || echo 0)"
  _mem_jobs=$(( _mem_kb / 1572864 ))
  [[ "${_mem_jobs}" -lt 1 ]] && _mem_jobs=1
  JOBS=$(( _nproc < _mem_jobs ? _nproc : _mem_jobs ))
else
  JOBS="${_nproc}"
fi
[[ "${JOBS}" -lt 1 ]] && JOBS=1
SKIP_SYSTEM_DEPS="OFF"
FORCE_REINSTALL="OFF"

usage() {
  cat <<EOF
Usage: $(basename "$0") [OPTIONS]

Options:
  --prefix <path>       Install prefix (default: ${INSTALL_PREFIX})
  --tag <version>       vsomeip version (default: ${VSOMEIP_TAG})
  --cxx-tag <version>   CycloneDDS-CXX version for CDR (default: ${CYCLONEDDS_CXX_TAG})
  --build-dir <path>    Build directory (default: \${HOME}/build-vsomeip)
  --jobs <N>            Parallel build jobs (default: auto)
  --skip-system-deps    Skip installing system dependencies
  --force               Force reinstall even if already present
  --help                Show this help message
EOF
  exit 0
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --prefix)
      INSTALL_PREFIX="$2"
      shift 2
      ;;
    --tag)
      VSOMEIP_TAG="$2"
      shift 2
      ;;
    --cxx-tag)
      CYCLONEDDS_CXX_TAG="$2"
      shift 2
      ;;
    --build-dir)
      BUILD_DIR="$2"
      shift 2
      ;;
    --jobs)
      JOBS="$2"
      shift 2
      ;;
    --skip-system-deps)
      SKIP_SYSTEM_DEPS="ON"
      shift
      ;;
    --force)
      FORCE_REINSTALL="ON"
      shift
      ;;
    --help)
      usage
      ;;
    *)
      echo "[ERROR] Unknown argument: $1" >&2
      exit 1
      ;;
  esac
done

if [[ "${FORCE_REINSTALL}" != "ON" ]] && { [[ -f "${INSTALL_PREFIX}/lib/libvsomeip3.so" ]] || [[ -f "${INSTALL_PREFIX}/lib/libvsomeip3.dylib" ]]; } && [[ -f "${INSTALL_PREFIX}/lib/liblwrcl_cdr.a" ]] && [[ -x "${INSTALL_PREFIX}/bin/routingmanagerd" ]]; then
  echo "[INFO] vsomeip + CDR already installed at ${INSTALL_PREFIX}. Skipping (use --force to reinstall)."
  exit 0
fi

SUDO=""
PKG_SUDO=""
if [[ "${EUID}" -ne 0 ]]; then
  if command -v sudo >/dev/null 2>&1; then
    SUDO="sudo"
    PKG_SUDO="sudo"
  else
    echo "[ERROR] Please run as root or install sudo." >&2
    exit 1
  fi
fi

fix_install_permissions() {
  if [[ -n "${SUDO}" ]]; then
    ${SUDO} chmod -R a+rX "${INSTALL_PREFIX}"
  else
    chmod -R a+rX "${INSTALL_PREFIX}" 2>/dev/null || true
  fi
}

echo "=== Installing vsomeip ${VSOMEIP_TAG} + CDR library to ${INSTALL_PREFIX} ==="

# ---------------------------------------------------------------------------
# 1. Install system dependencies
# ---------------------------------------------------------------------------
if [[ "${SKIP_SYSTEM_DEPS}" != "ON" ]]; then
  if command -v apt-get &>/dev/null; then
    echo "--- Installing system dependencies (apt) ---"
    ${PKG_SUDO} apt-get update -qq
    # Boost/build tools – always needed
    ${PKG_SUDO} apt-get install -y --no-install-recommends \
        build-essential git \
        libboost-system-dev libboost-thread-dev libboost-log-dev \
        libboost-filesystem-dev
    # cmake: skip if already present (e.g. Kitware PPA version) to avoid
    # dependency conflicts with distro-provided cmake-data.
    if ! command -v cmake &>/dev/null; then
      ${PKG_SUDO} apt-get install -y --no-install-recommends cmake
    else
      echo "  cmake $(cmake --version | head -1 | awk '{print $3}') already installed – skipping."
    fi
  elif command -v pacman &>/dev/null; then
    echo "--- Installing system dependencies (pacman) ---"
    ${SUDO} pacman -Sy --noconfirm base-devel cmake git boost
  elif command -v brew &>/dev/null; then
    echo "--- Installing system dependencies (brew) ---"
    brew update
    brew install git || true
    "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/install_boost_macos.sh"
    "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/install_cmake_macos.sh"
  else
    echo "[WARN] Unknown package manager. Ensure cmake, git, and boost are installed."
  fi
fi

# ---------------------------------------------------------------------------
# 2. Create install directory
# ---------------------------------------------------------------------------
${SUDO} mkdir -p "${INSTALL_PREFIX}"
if [[ -n "${SUDO}" ]]; then
  ${SUDO} chown -R "$(id -u):$(id -g)" "${INSTALL_PREFIX}"
fi

# ---------------------------------------------------------------------------
# 3. Clone and build vsomeip
# ---------------------------------------------------------------------------
rm -rf "${BUILD_DIR}"
mkdir -p "${BUILD_DIR}"
cd "${BUILD_DIR}"

git clone --depth 1 --branch "${VSOMEIP_TAG}" https://github.com/COVESA/vsomeip.git vsomeip
cd vsomeip

if [[ "$(uname -s)" == "Darwin" ]]; then
    # vsomeip 3.8 only tells Linux/QNX apart from Windows. On macOS, take the
    # POSIX branch where the alternative is Windows-only code, and keep the
    # generic (non-Linux) branch for Linux-only features: netlink,
    # SO_BINDTODEVICE, TCP_USER_TIMEOUT, TIOCOUTQ, thread names and UNIX
    # domain sockets (local routing falls back to TCP, as on Windows).
    # Every patch must apply; a silent mismatch would only surface later as
    # a compile error far away from the cause.
    darwin_patch() {
        local file="$1" expr="$2" before
        before="$(shasum "${file}")"
        perl -0pi -e "${expr}" "${file}"
        if [[ "$(shasum "${file}")" == "${before}" ]]; then
            echo "[ERROR] macOS patch did not apply to ${file} (vsomeip ${VSOMEIP_TAG})" >&2
            exit 1
        fi
    }
    LQ='#if defined\(__linux__\) \|\| defined\(__QNX__\)'
    LQA='#if defined(__linux__) || defined(__QNX__) || defined(__APPLE__)'

    # poll() instead of ::WSAPoll()
    darwin_patch implementation/endpoints/src/tcp_server_endpoint_impl.cpp \
        "s/${LQ}(\s+int ready_fds_count = ::poll)/${LQA}\$1/"
    # <arpa/inet.h> instead of <Winsock2.h>
    darwin_patch implementation/endpoints/src/tp.cpp "s/${LQ}(\s+#include <arpa\/inet\.h>)/${LQA}\$1/"
    darwin_patch implementation/endpoints/src/tp_message.cpp "s/${LQ}(\s+#include <arpa\/inet\.h>)/${LQA}\$1/"
    # POSIX headers
    darwin_patch implementation/routing/src/routing_manager_impl.cpp "s/${LQ}(\s+#include <unistd\.h>)/${LQA}\$1/"
    darwin_patch implementation/routing/src/routing_manager_client.cpp "s/${LQ}(\s+#include <unistd\.h>)/${LQA}\$1/"
    darwin_patch implementation/configuration/include/internal.hpp.in "s/${LQ}(\s+#include <pthread\.h>)/${LQA}\$1/"
    # UDP socket options: the UDP server uses them outside of Linux/QNX guards
    # (only #ifndef _WIN32), so declare and implement them on macOS too.
    # SO_BINDTODEVICE and SO_RCVBUFFORCE do not exist there; the templates
    # still name them, so define them as invalid options. setsockopt() would
    # then fail at run time, which only happens when a device is configured
    # (SO_RCVBUFFORCE is only used on Linux).
    darwin_patch implementation/endpoints/include/socket_options.hpp \
        "s/${LQ}(\s+#pragma once)/${LQA}\$1/"
    darwin_patch implementation/endpoints/include/socket_options.hpp \
        's/(#include <sys\/time\.h>\n)/$1\n#if defined(__APPLE__)\n#ifndef SO_BINDTODEVICE\n#define SO_BINDTODEVICE (-1)\n#endif\n#ifndef SO_RCVBUFFORCE\n#define SO_RCVBUFFORCE (-1)\n#endif\n#endif\n/'
    darwin_patch implementation/endpoints/include/udp_socket.hpp \
        "s/${LQ}(\s+virtual void set_option\(udp_bind_to_device)/${LQA}\$1/"
    darwin_patch implementation/endpoints/include/asio_udp_socket.hpp \
        "s/${LQ}(\s+void set_option\(udp_bind_to_device)/${LQA}\$1/"
    # No netlink on macOS: treat the interface and the SD route as up, as on
    # Windows/QNX, so service discovery starts.
    darwin_patch implementation/routing/src/routing_manager_impl.cpp \
        's/#if defined\(_WIN32\) \|\| defined\(__QNX__\)(\s+if_state_running_ = true;)/#if defined(_WIN32) || defined(__QNX__) || defined(__APPLE__)$1/'
    # The routing lock file's struct flock is initialized in Linux field
    # order; macOS orders the fields differently (l_type would be 0 and
    # fcntl fails), so routingmanagerd never becomes the routing manager.
    darwin_patch implementation/utility/src/utility.cpp \
        's/struct flock its_lock_data = \{F_WRLCK, SEEK_SET, 0, 0, 0\};/struct flock its_lock_data {};\n    its_lock_data.l_type = F_WRLCK;\n    its_lock_data.l_whence = SEEK_SET;/'

    # CMake: no librt, no GNU ld -wrap/--as-needed, no libstdc++, no UDS sources
    darwin_patch CMakeLists.txt \
        's/(\nelse\(\)\n    set\(CMAKE_CXX_FLAGS "\$\{CMAKE_CXX_FLAGS\} \$\{OS_CXX_FLAGS\})/\nelseif(APPLE)\n    set(CMAKE_CXX_FLAGS "\${CMAKE_CXX_FLAGS} -g")\n    set(USE_RT "")$1/'
    darwin_patch CMakeLists.txt \
        's/    else \(\)(\n        # add syscall wrappers to deal with CLOEXEC \+ react on certain errors)/    elseif (NOT APPLE)$1/'
    darwin_patch CMakeLists.txt \
        's/if\(NOT WIN32\)(\n    target_link_options\(\$\{VSOMEIP_NAME\} PRIVATE "LINKER:-as-needed"\))/if(NOT WIN32 AND NOT APPLE)$1/'
    darwin_patch CMakeLists.txt \
        's/if \(WIN32\)(\nlist\(FILTER \$\{VSOMEIP_NAME\}_SRC EXCLUDE REGEX "\.\*uds\.\*"\))/if (WIN32 OR APPLE)$1/'
    darwin_patch examples/routingmanagerd/CMakeLists.txt \
        's/if \(CMAKE_CXX_COMPILER_ID MATCHES "Clang"\)/if (CMAKE_CXX_COMPILER_ID MATCHES "Clang" AND NOT APPLE)/'
fi

mkdir -p build && cd build

CMAKE_EXTRA_ARGS=()
if [[ "$(uname -s)" == "Darwin" ]]; then
    # __APPLE_USE_RFC_3542 exposes IPV6_PKTINFO / IPV6_RECVPKTINFO
    CMAKE_CXX_FLAGS_EXTRA="-DVSOMEIP_INTERNAL_BASE_PORT=51234 -D__APPLE_USE_RFC_3542"
else
    CMAKE_CXX_FLAGS_EXTRA="-Wno-stringop-overflow"
fi
if [[ "$(uname -s)" == "Darwin" ]] && command -v brew >/dev/null 2>&1; then
    BOOST_PREFIX="$(brew --prefix boost@1.85 2>/dev/null || true)"
    if [[ -n "${BOOST_PREFIX}" && -d "${BOOST_PREFIX}/include/boost" ]]; then
        CMAKE_EXTRA_ARGS+=(
            -DCMAKE_POLICY_DEFAULT_CMP0167=OLD
            -DBoost_NO_BOOST_CMAKE=ON
            -DBoost_ROOT="${BOOST_PREFIX}"
            -DBOOST_ROOT="${BOOST_PREFIX}"
            -DBoost_INCLUDE_DIR="${BOOST_PREFIX}/include"
            -DBOOST_INCLUDEDIR="${BOOST_PREFIX}/include"
            -DBOOST_LIBRARYDIR="${BOOST_PREFIX}/lib"
        )
        CMAKE_CXX_FLAGS_EXTRA="${CMAKE_CXX_FLAGS_EXTRA} -I${BOOST_PREFIX}/include"
    else
        echo "[ERROR] boost@1.85 not found. Run scripts/install_boost_macos.sh or omit --skip-system-deps." >&2
        exit 1
    fi
fi

cmake .. \
    -DCMAKE_INSTALL_PREFIX="${INSTALL_PREFIX}" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_STANDARD=17 \
    -DBUILD_SHARED_LIBS=ON \
    -DVSOMEIP_INSTALL_ROUTINGMANAGERD=ON \
    -DCMAKE_INSTALL_RPATH="${INSTALL_PREFIX}/lib" \
    -DCMAKE_CXX_FLAGS="${CMAKE_CXX_FLAGS_EXTRA}" \
    "${CMAKE_EXTRA_ARGS[@]}"

make -j"${JOBS}" || make -j1
${SUDO} make install

if [[ "$(uname -s)" == "Darwin" ]]; then
    if [[ -f "${INSTALL_PREFIX}/lib/libvsomeip3.3.dylib" ]]; then
        ${SUDO} ln -sf "libvsomeip3.3.dylib" "${INSTALL_PREFIX}/lib/libvsomeip3.so.3"
    fi
    if [[ -f "${INSTALL_PREFIX}/lib/libvsomeip3.dylib" ]]; then
        ${SUDO} ln -sf "libvsomeip3.dylib" "${INSTALL_PREFIX}/lib/libvsomeip3.so"
    fi
fi

# Ensure user-owned install tree for subsequent CDR stub installation
if [[ -n "${SUDO}" ]]; then
  ${SUDO} chown -R "$(id -u):$(id -g)" "${INSTALL_PREFIX}"
fi
fix_install_permissions

# ---------------------------------------------------------------------------
# 4. Create default vsomeip configuration
# ---------------------------------------------------------------------------
${SUDO} mkdir -p "${INSTALL_PREFIX}/etc"
cat <<'VSOMEIP_CFG' | ${SUDO} tee "${INSTALL_PREFIX}/etc/vsomeip-lwrcl.json" > /dev/null
{
    "unicast": "127.0.0.1",
    "logging": {
        "level": "warning",
        "console": "true",
        "file": { "enable": "false" },
        "dlt": "false"
    },
    "applications": [
        { "name": "routingmanagerd", "id": "0x0001" },
        { "name": "my_subscriber", "id": "0x0002" },
        { "name": "my_publisher", "id": "0x0003" }
    ],
    "services": [],
    "routing": {
        "host": {
            "name": "routingmanagerd",
            "unicast": "127.0.0.1",
            "port": "31490"
        },
        "guests": {
            "unicast": "127.0.0.1",
            "ports": [
                { "first": "31500", "last": "31599" }
            ]
        }
    },
    "service-discovery": {
        "enable": "true",
        "multicast": "224.244.224.245",
        "port": "30490",
        "protocol": "udp",
        "initial_delay_min": "10",
        "initial_delay_max": "100",
        "repetitions_base_delay": "200",
        "repetitions_max": "3",
        "ttl": "3",
        "cyclic_offer_delay": "2000",
        "request_response_delay": "1500"
    }
}
VSOMEIP_CFG

# ---------------------------------------------------------------------------
# 5. Build CDR serialization library from cyclonedds-cxx (no DDS runtime)
# ---------------------------------------------------------------------------
echo ""
echo "=== Building CDR serialization library ==="

cd "${BUILD_DIR}"
git clone --depth 1 --branch "${CYCLONEDDS_CXX_TAG}" https://github.com/eclipse-cyclonedds/cyclonedds-cxx.git cyclonedds-cxx
cd cyclonedds-cxx

CDR_SRC_BASE="src/ddscxx"
CDR_INC="${CDR_SRC_BASE}/include"
CDR_CPP="${CDR_SRC_BASE}/src/org/eclipse/cyclonedds/core/cdr"

# --- 5a. Install CDR headers from cyclonedds-cxx ---
echo "--- Installing CDR headers ---"
mkdir -p "${INSTALL_PREFIX}/include/org/eclipse/cyclonedds/core/cdr"
cp "${CDR_INC}"/org/eclipse/cyclonedds/core/cdr/*.hpp "${INSTALL_PREFIX}/include/org/eclipse/cyclonedds/core/cdr/"
if [[ -f "${CDR_INC}/org/eclipse/cyclonedds/core/type_helpers.hpp" ]]; then
    cp "${CDR_INC}/org/eclipse/cyclonedds/core/type_helpers.hpp" "${INSTALL_PREFIX}/include/org/eclipse/cyclonedds/core/type_helpers.hpp"
fi
if [[ -f "${CDR_INC}/org/eclipse/cyclonedds/util/ostream_operators.hpp" ]]; then
    mkdir -p "${INSTALL_PREFIX}/include/org/eclipse/cyclonedds/util"
    cp "${CDR_INC}/org/eclipse/cyclonedds/util/ostream_operators.hpp" "${INSTALL_PREFIX}/include/org/eclipse/cyclonedds/util/ostream_operators.hpp"
fi

# Patch cdr_stream.hpp: add missing #include <cstring> for memcpy
CDR_STREAM_HDR="${INSTALL_PREFIX}/include/org/eclipse/cyclonedds/core/cdr/cdr_stream.hpp"
if ! grep -q '<cstring>' "${CDR_STREAM_HDR}" 2>/dev/null; then
    if [[ "$(uname -s)" == "Darwin" ]]; then
        sed -i '' 's|#include <cassert>|#include <cassert>\
#include <cstring>|' "${CDR_STREAM_HDR}"
    else
        sed -i 's|#include <cassert>|#include <cassert>\n#include <cstring>|' "${CDR_STREAM_HDR}"
    fi
    echo "  Patched cdr_stream.hpp: added #include <cstring>"
fi

# --- 5b. Create stub headers for external CycloneDDS dependencies ---
echo "--- Creating stub headers ---"

# dds/features.hpp – Minimal feature flags for standalone CDR headers
mkdir -p "${INSTALL_PREFIX}/include/dds"
cat > "${INSTALL_PREFIX}/include/dds/features.hpp" << 'FEATURES_HPP'
#ifndef __OMG_DDS_DDSCXX_FEATURES_HPP__
#define __OMG_DDS_DDSCXX_FEATURES_HPP__

#define DDSCXX_HAS_TYPELIB 1
#define DDSCXX_HAS_TOPIC_DISCOVERY 1
/* #undef DDSCXX_USE_BOOST */
#define DDSCXX_HAS_QOS_PROVIDER 1

#endif /* __OMG_DDS_DDSCXX_FEATURES_HPP__ */
FEATURES_HPP

# dds/ddsrt/endian.h – Platform endianness detection (pure preprocessor)
mkdir -p "${INSTALL_PREFIX}/include/dds/ddsrt"
cat > "${INSTALL_PREFIX}/include/dds/ddsrt/endian.h" << 'ENDIAN_H'
/*
 * Stub endian.h – standalone replacement for CycloneDDS ddsrt/endian.h
 * Provides DDSRT_ENDIAN, DDSRT_LITTLE_ENDIAN, DDSRT_BIG_ENDIAN macros.
 */
#ifndef DDSRT_ENDIAN_H
#define DDSRT_ENDIAN_H

#define DDSRT_LITTLE_ENDIAN 1
#define DDSRT_BIG_ENDIAN    2

#if defined(__BYTE_ORDER__)
  #if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    #define DDSRT_ENDIAN DDSRT_LITTLE_ENDIAN
  #else
    #define DDSRT_ENDIAN DDSRT_BIG_ENDIAN
  #endif
#elif defined(_WIN32) || defined(__x86_64__) || defined(__i386__) \
      || defined(__aarch64__) || defined(__arm__)
  #define DDSRT_ENDIAN DDSRT_LITTLE_ENDIAN
#else
  #define DDSRT_ENDIAN DDSRT_BIG_ENDIAN
#endif

#endif /* DDSRT_ENDIAN_H */
ENDIAN_H

# dds/core/macros.hpp – OMG_DDS_API / warning macros
mkdir -p "${INSTALL_PREFIX}/include/dds/core"
cat > "${INSTALL_PREFIX}/include/dds/core/macros.hpp" << 'MACROS_HPP'
/*
 * Stub macros.hpp – standalone replacement for CycloneDDS dds/core/macros.hpp
 */
#ifndef OMG_DDS_CORE_MACROS_HPP_
#define OMG_DDS_CORE_MACROS_HPP_

#define OMG_DDS_API
#define DDSCXX_WARNING_MSVC_OFF(x)
#define DDSCXX_WARNING_MSVC_ON(x)

#endif /* OMG_DDS_CORE_MACROS_HPP_ */
MACROS_HPP

# dds/topic/TopicTraits.hpp – stub for generated data type headers
mkdir -p "${INSTALL_PREFIX}/include/dds/topic"
cat > "${INSTALL_PREFIX}/include/dds/topic/TopicTraits.hpp" << 'TOPICTRAITS_HPP'
/*
 * Stub TopicTraits.hpp – standalone replacement for CDR-only builds.
 * Provides all declarations that idlc-generated code specializes.
 */
#ifndef OMG_DDS_TOPIC_TOPIC_TRAITS_HPP_
#define OMG_DDS_TOPIC_TOPIC_TRAITS_HPP_

#include <string>
#include <cstdint>
#include <cstddef>

#include "org/eclipse/cyclonedds/core/cdr/basic_cdr_ser.hpp"
#include "org/eclipse/cyclonedds/core/cdr/cdr_enums.hpp"

/* ------------------------------------------------------------------ */
/* org::eclipse::cyclonedds::topic::TopicTraits<TOPIC>                */
/* ------------------------------------------------------------------ */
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

/* ------------------------------------------------------------------ */
/* dds::topic – is_topic_type, topic_type_name, topic_type_support    */
/* ------------------------------------------------------------------ */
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

#endif /* OMG_DDS_TOPIC_TOPIC_TRAITS_HPP_ */
TOPICTRAITS_HPP

# org/eclipse/cyclonedds/topic/datatopic.hpp – empty stub
mkdir -p "${INSTALL_PREFIX}/include/org/eclipse/cyclonedds/topic"
cat > "${INSTALL_PREFIX}/include/org/eclipse/cyclonedds/topic/datatopic.hpp" << 'DATATOPIC_HPP'
/*
 * Stub datatopic.hpp – empty replacement for CDR-only builds.
 * The real datatopic.hpp provides DDS transport serdata functions
 * which are not needed for SOME/IP transport.
 */
#ifndef CYCLONEDDS_TOPIC_DATATOPIC_HPP_
#define CYCLONEDDS_TOPIC_DATATOPIC_HPP_

/**
 * No-op stub for CDR-only (SOME/IP) builds.
 * idlc -l cxx emits DDSCXX_IMPL_TYPE(T) at the end of generated .cpp
 * files; with SOME/IP transport the DDS topic registration is unused,
 * so we define the macro as a no-op.
 */
#define DDSCXX_IMPL_TYPE(T)

#endif /* CYCLONEDDS_TOPIC_DATATOPIC_HPP_ */
DATATOPIC_HPP

# dds/dds.hpp – stub for snake_case wrapper headers
mkdir -p "${INSTALL_PREFIX}/include/dds"
cat > "${INSTALL_PREFIX}/include/dds/dds.hpp" << 'DDS_HPP'
/*
 * Stub dds/dds.hpp – standalone replacement for CDR-only builds.
 * The real dds/dds.hpp pulls in the entire CycloneDDS-CXX API.
 * This stub only provides the TopicTraits header which is needed
 * by idlc-generated data type headers.
 */
#ifndef DDS_DDS_HPP_
#define DDS_DDS_HPP_

#include "dds/topic/TopicTraits.hpp"

#endif /* DDS_DDS_HPP_ */
DDS_HPP

# --- 5c. Build CDR static library ---
echo "--- Building CDR static library ---"

CDR_BUILD_DIR="${BUILD_DIR}/cdr-build"
mkdir -p "${CDR_BUILD_DIR}"

# Create a minimal CMakeLists.txt for building the CDR library
cat > "${CDR_BUILD_DIR}/CMakeLists.txt" << CDR_CMAKE
cmake_minimum_required(VERSION 3.14)
project(lwrcl_cdr LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# The CDR source files from cyclonedds-cxx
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

cd "${CDR_BUILD_DIR}"
cmake . \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="${INSTALL_PREFIX}" \
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON

make -j"${JOBS}"
make install

# --- 5d. Create CMake config stubs for CycloneDDS / CycloneDDS-CXX ---
# These allow find_package(CycloneDDS) to resolve to the CDR-only library
# when building data types for the vsomeip backend.
echo "--- Creating CMake config stubs ---"

mkdir -p "${INSTALL_PREFIX}/lib/cmake/CycloneDDS"
cat > "${INSTALL_PREFIX}/lib/cmake/CycloneDDS/CycloneDDSConfig.cmake" << 'CYCLONE_CFG'
# ===========================================================================
# Stub CycloneDDSConfig.cmake – CDR-only build (no DDS runtime)
# ===========================================================================
# This config provides the CycloneDDS::ddsc imported target pointing to the
# standalone CDR serialization library (liblwrcl_cdr.a).
# ===========================================================================
if(TARGET CycloneDDS::ddsc)
    return()
endif()

get_filename_component(_CDR_PREFIX "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)

add_library(CycloneDDS::ddsc STATIC IMPORTED GLOBAL)
set_target_properties(CycloneDDS::ddsc PROPERTIES
    IMPORTED_LOCATION "${_CDR_PREFIX}/lib/liblwrcl_cdr.a"
    INTERFACE_INCLUDE_DIRECTORIES "${_CDR_PREFIX}/include"
)

# Handle COMPONENTS (lifecycle_msgs etc. request COMPONENTS CXX)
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
# ===========================================================================
# Stub CycloneDDS-CXXConfig.cmake – CDR-only build (no DDS runtime)
# ===========================================================================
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

# ---------------------------------------------------------------------------
# 6. Verify installation
# ---------------------------------------------------------------------------
echo ""
echo "=== vsomeip ${VSOMEIP_TAG} + CDR installation complete ==="
echo "  Install prefix: ${INSTALL_PREFIX}"
echo "  Libraries:      ${INSTALL_PREFIX}/lib/"
echo "  Headers:        ${INSTALL_PREFIX}/include/"
echo "  CDR library:    ${INSTALL_PREFIX}/lib/liblwrcl_cdr.a"
echo "  CMake configs:  ${INSTALL_PREFIX}/lib/cmake/"
echo "  Config:         ${INSTALL_PREFIX}/etc/vsomeip-lwrcl.json"
echo ""
echo "Set the following environment variables before using:"
if [[ "$(uname -s)" == "Darwin" ]]; then
  echo "  export DYLD_LIBRARY_PATH=${INSTALL_PREFIX}/lib:\${DYLD_LIBRARY_PATH:-}"
else
  echo "  export LD_LIBRARY_PATH=${INSTALL_PREFIX}/lib:\${LD_LIBRARY_PATH:-}"
fi
echo "  export VSOMEIP_CONFIGURATION=${INSTALL_PREFIX}/etc/vsomeip-lwrcl.json"
echo ""
echo "NOTE: CycloneDDS is NO LONGER needed at runtime."
echo "      idlc from CycloneDDS is still needed at build time for data type generation."
echo ""

ls -la "${INSTALL_PREFIX}/lib/libvsomeip"* 2>/dev/null || echo "[INFO] Check lib directory"
ls -la "${INSTALL_PREFIX}/lib/liblwrcl_cdr"* 2>/dev/null || echo "[INFO] Check CDR library"
