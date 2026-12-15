#!/bin/bash
# Build lwrcl (liblwrcl.so, tf2, tf2_ros) for Android with the NDK.
#
# Usage: ./build_lwrcl_android.sh [fastdds|zenoh] [install|clean]
#   (legacy form "./build_lwrcl_android.sh [install|clean]" builds fastdds)
set -euo pipefail

LWRCL_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=scripts/android_common.sh
source "${LWRCL_ROOT}/scripts/android_common.sh"
lwrcl_android_parse_args "$@"
lwrcl_android_setup

BUILD_DIR="${LWRCL_ROOT}/lwrcl/build_android/${LWRCL_ANDROID_BACKEND}/${ANDROID_ABI}/api${ANDROID_API}"

if [ "${LWRCL_ANDROID_ACTION}" = "clean" ]; then
  rm -rf "${BUILD_DIR}"
  echo "Cleaned ${BUILD_DIR}"
  exit 0
fi

cmake -S "${LWRCL_ROOT}/lwrcl" -B "${BUILD_DIR}" \
  "${LWRCL_ANDROID_CMAKE_ARGS[@]}" \
  "${LWRCL_ANDROID_BACKEND_CMAKE_ARGS[@]}" \
  -DBUILD_FFI="${BUILD_FFI:-OFF}"

cmake --build "${BUILD_DIR}" -j "${JOBS}"

if [ "${LWRCL_ANDROID_ACTION}" = "install" ]; then
  cmake --install "${BUILD_DIR}" --prefix "${ANDROID_PREFIX}"
fi
