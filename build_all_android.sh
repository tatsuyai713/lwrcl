#!/bin/bash
# Build and install everything lwrcl needs on Android for one backend:
#   middleware (Fast DDS or zenoh-c/zenoh-cpp/lwrcl_cdr) -> libraries (yaml-cpp)
#   -> data types -> lwrcl -> C++ examples
# All of it goes to ${ANDROID_PREFIX} (default: /opt/android/<backend>/<ABI>).
#
# Usage: ./build_all_android.sh [fastdds|zenoh] [clean]
set -euo pipefail

LWRCL_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=scripts/android_common.sh
source "${LWRCL_ROOT}/scripts/android_common.sh"
lwrcl_android_parse_args "$@"
BACKEND="${LWRCL_ANDROID_BACKEND}"

if [ "${LWRCL_ANDROID_ACTION}" = "clean" ]; then
  export ANDROID_ABI ANDROID_API
  for s in apps lwrcl data_types libraries; do
    "${LWRCL_ROOT}/build_${s}_android.sh" "${BACKEND}" clean || true
  done
  exit 0
fi

# Resolve NDK / ABI / prefix once and pass them on to every step.
LWRCL_ANDROID_SKIP_DEP_CHECK=1
lwrcl_android_setup
unset LWRCL_ANDROID_SKIP_DEP_CHECK
export ANDROID_NDK_HOME ANDROID_ABI ANDROID_API ANDROID_PREFIX BUILD_TYPE JOBS

if [ "${BACKEND}" = "fastdds" ]; then
  if [ ! -d "${ANDROID_PREFIX}/share/fastdds/cmake" ] || [ "${FORCE_DEPS:-0}" = "1" ]; then
    "${LWRCL_ROOT}/scripts/install_fast_dds_android.sh" \
      --abi "${ANDROID_ABI}" --api "${ANDROID_API}" --prefix "${ANDROID_PREFIX}" --jobs "${JOBS}"
  else
    echo "[INFO] Fast DDS already installed in ${ANDROID_PREFIX} (FORCE_DEPS=1 to rebuild)"
  fi
else
  ZENOH_ARGS=(--abi "${ANDROID_ABI}" --api "${ANDROID_API}" --prefix "${ANDROID_PREFIX}" --jobs "${JOBS}")
  if [ "${FORCE_DEPS:-0}" = "1" ]; then
    ZENOH_ARGS+=(--force)
  fi
  "${LWRCL_ROOT}/scripts/install_zenoh_android.sh" "${ZENOH_ARGS[@]}"
fi

"${LWRCL_ROOT}/build_libraries_android.sh" "${BACKEND}" install
"${LWRCL_ROOT}/build_data_types_android.sh" "${BACKEND}" install
"${LWRCL_ROOT}/build_lwrcl_android.sh" "${BACKEND}" install
"${LWRCL_ROOT}/build_apps_android.sh" "${BACKEND}" install

echo ""
echo "[OK] lwrcl (${BACKEND}) for Android ${ANDROID_ABI} installed to ${ANDROID_PREFIX}"
echo "     Run an example on a device:  ./deploy_android.sh ${BACKEND} run example_class_pubsub_executor"
