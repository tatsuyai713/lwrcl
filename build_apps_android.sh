#!/bin/bash
# Build the lwrcl C++ examples (apps/lwrcl_example) as Android native
# executables. They are installed to ${ANDROID_PREFIX}/bin and can be run on a
# device with ./deploy_android.sh.
#
# Usage: ./build_apps_android.sh [fastdds|zenoh] [install|clean]
set -euo pipefail

LWRCL_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=scripts/android_common.sh
source "${LWRCL_ROOT}/scripts/android_common.sh"
lwrcl_android_parse_args "$@"
lwrcl_android_setup

BUILD_DIR="${LWRCL_ROOT}/apps/build_android/${LWRCL_ANDROID_BACKEND}/${ANDROID_ABI}/api${ANDROID_API}"

if [ "${LWRCL_ANDROID_ACTION}" = "clean" ]; then
  rm -rf "${BUILD_DIR}"
  echo "Cleaned ${BUILD_DIR}"
  exit 0
fi

EXTRA_ARGS=()
if [ "${LWRCL_ANDROID_BACKEND}" = "zenoh" ]; then
  EXTRA_ARGS+=(-DDDS_PREFIX="${IDLC_PREFIX:-/opt/cyclonedds}")
fi

cmake -S "${LWRCL_ROOT}/apps" -B "${BUILD_DIR}" \
  "${LWRCL_ANDROID_CMAKE_ARGS[@]}" \
  "${LWRCL_ANDROID_BACKEND_CMAKE_ARGS[@]}" \
  ${EXTRA_ARGS[@]+"${EXTRA_ARGS[@]}"}

cmake --build "${BUILD_DIR}" -j "${JOBS}"

if [ "${LWRCL_ANDROID_ACTION}" = "install" ]; then
  cmake --install "${BUILD_DIR}" --prefix "${ANDROID_PREFIX}"
fi
