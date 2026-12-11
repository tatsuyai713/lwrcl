#!/bin/bash
# Deploy lwrcl executables to an Android device with adb (Android counterpart
# of deploy_qnx.sh) and optionally run them.
#
# Usage (add x86_64 for an x86_64 build; arm64-v8a is the default):
#   ./deploy_android.sh [fastdds|zenoh] deploy <executable_path>
#       Push one executable plus the shared libraries it needs (resolved from
#       its DT_NEEDED entries in ${ANDROID_PREFIX}/lib and the NDK), a config/
#       directory next to it and fastdds.xml, to <device dir>/<name>/.
#   ./deploy_android.sh [fastdds|zenoh] run <executable_path|example_name> [args...]
#       Deploy, then run it on the device (Ctrl+C stops it).
#       A bare name is looked up in ${ANDROID_PREFIX}/bin and bin/advanced.
#   ./deploy_android.sh [fastdds|zenoh] push
#       Push the whole runtime (${ANDROID_PREFIX}/lib/*.so, bin/) to <device dir>/.
#
# Device dir: ${ANDROID_DEVICE_DIR:-/data/local/tmp/lwrcl}/<backend>
# Environment forwarded to the program when set on the host:
#   ROS_DOMAIN_ID, ZENOH_ROUTER, ZENOH_SESSION_CONFIG_URI, ZENOH_CONFIG_OVERRIDE,
#   FASTDDS_DEFAULT_PROFILES_FILE
# ADB (default: adb, or the SDK's platform-tools/adb) and ANDROID_SERIAL select
# the adb binary and the device.
set -euo pipefail

LWRCL_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=scripts/android_common.sh
source "${LWRCL_ROOT}/scripts/android_common.sh"

usage() {
  sed -n '2,22p' "$0" | sed 's/^# \{0,1\}//'
}

# ABI selection: arm64-v8a (default) | x86_64, anywhere in the args.
lwrcl_android_extract_target_args "$@"
set -- ${LWRCL_ANDROID_REST_ARGS[@]+"${LWRCL_ANDROID_REST_ARGS[@]}"}

BACKEND="${LWRCL_ANDROID_BACKEND:-fastdds}"
if [ $# -gt 0 ] && { [ "$1" = "fastdds" ] || [ "$1" = "zenoh" ]; }; then
  BACKEND="$1"
  shift
fi
MODE="${1:-}"
[ $# -gt 0 ] && shift
case "${MODE}" in
  deploy|run|push) ;;
  -h|--help) usage; exit 0 ;;
  "") usage >&2; exit 1 ;;
  *) echo "[ERROR] Unknown mode: ${MODE}" >&2; usage >&2; exit 1 ;;
esac

LWRCL_ANDROID_BACKEND="${BACKEND}"
LWRCL_ANDROID_ACTION="clean"   # read-only use: do not create the prefix
lwrcl_android_setup >/dev/null
if [ ! -d "${ANDROID_PREFIX}/lib" ]; then
  echo "[ERROR] ${ANDROID_PREFIX}/lib not found. Run ./build_all_android.sh ${BACKEND} first." >&2
  exit 1
fi

ADB="${ADB:-}"
if [ -z "${ADB}" ]; then
  if command -v adb >/dev/null 2>&1; then
    ADB="adb"
  elif [ -x "${NDK}/../../platform-tools/adb" ]; then
    ADB="$(cd "${NDK}/../../platform-tools" && pwd)/adb"
  else
    echo "[ERROR] adb not found (put platform-tools on PATH or set ADB=/path/to/adb)." >&2
    exit 1
  fi
fi

DEVICE_BASE="${ANDROID_DEVICE_DIR:-/data/local/tmp/lwrcl}/${BACKEND}"
READELF="${NDK_TOOLCHAIN_BIN}/llvm-readelf"

device_env() {
  local env="LD_LIBRARY_PATH=$1"
  local var
  for var in ROS_DOMAIN_ID ZENOH_ROUTER ZENOH_SESSION_CONFIG_URI ZENOH_CONFIG_OVERRIDE FASTDDS_DEFAULT_PROFILES_FILE; do
    if [ -n "${!var:-}" ]; then
      env="${env} ${var}='${!var}'"
    fi
  done
  printf '%s' "${env}"
}

# Copy into $2 every non-system shared library $1 depends on (recursively).
collect_deps() {
  local exe="$1" out_dir="$2"
  local libcxx=""
  libcxx="$(lwrcl_android_libcxx_shared)" || true
  local -a queue=("${exe}")
  local -A seen=()
  while [ ${#queue[@]} -gt 0 ]; do
    local current="${queue[0]}"
    queue=("${queue[@]:1}")
    local dep
    while IFS= read -r dep; do
      [ -n "${dep}" ] || continue
      [ -z "${seen[${dep}]:-}" ] || continue
      seen[${dep}]=1
      local found=""
      if [ -f "${ANDROID_PREFIX}/lib/${dep}" ]; then
        found="${ANDROID_PREFIX}/lib/${dep}"
      elif [ "${dep}" = "libc++_shared.so" ] && [ -n "${libcxx}" ]; then
        found="${libcxx}"
      fi
      if [ -n "${found}" ]; then
        cp -L "${found}" "${out_dir}/"
        queue+=("${found}")
      fi
      # Anything else (libc, libm, libdl, liblog, ...) is provided by Android.
    done < <("${READELF}" -d "${current}" 2>/dev/null | sed -n 's/.*(NEEDED).*\[\(.*\)\]/\1/p')
  done
}

# Deploy one executable to ${DEVICE_BASE}/<name>/ and print its device dir.
deploy_executable() {
  local exe="$1"
  local name
  name="$(basename "${exe}")"
  local remote="${DEVICE_BASE}/${name}"
  local stage
  stage="$(mktemp -d)"
  mkdir -p "${stage}/${name}/lib"

  cp "${exe}" "${stage}/${name}/"
  collect_deps "${exe}" "${stage}/${name}/lib"
  local exe_dir
  exe_dir="$(dirname "${exe}")"
  if [ -d "${exe_dir}/config" ]; then
    cp -r "${exe_dir}/config" "${stage}/${name}/"
  fi
  if [ "${BACKEND}" = "fastdds" ]; then
    if [ -f "./fastdds.xml" ]; then
      cp "./fastdds.xml" "${stage}/${name}/"
    elif [ -f "${LWRCL_ROOT}/lwrcl/fastdds/lwrcl/fastdds.xml" ]; then
      cp "${LWRCL_ROOT}/lwrcl/fastdds/lwrcl/fastdds.xml" "${stage}/${name}/"
    fi
  fi

  echo "[INFO] Deploying ${name} with $(find "${stage}/${name}/lib" -type f | wc -l) libraries to ${remote}" >&2
  "${ADB}" shell "rm -rf '${remote}' && mkdir -p '${DEVICE_BASE}'" >&2
  "${ADB}" push "${stage}/${name}" "${DEVICE_BASE}/" >/dev/null
  "${ADB}" shell "chmod 755 '${remote}/${name}'" >&2
  rm -rf "${stage}"
  printf '%s\n' "${remote}"
}

push_runtime() {
  local stage
  stage="$(mktemp -d)"
  mkdir -p "${stage}/lib" "${stage}/bin"
  find "${ANDROID_PREFIX}/lib" -maxdepth 1 -name '*.so*' \( -type f -o -type l \) -exec cp -L {} "${stage}/lib/" \;
  local libcxx
  if libcxx="$(lwrcl_android_libcxx_shared)"; then
    cp "${libcxx}" "${stage}/lib/"
  fi
  if [ -d "${ANDROID_PREFIX}/bin" ]; then
    cp -r "${ANDROID_PREFIX}/bin/." "${stage}/bin/"
  fi
  echo "[INFO] Pushing $(find "${stage}" -type f | wc -l) files to ${DEVICE_BASE}"
  "${ADB}" shell "mkdir -p '${DEVICE_BASE}'"
  "${ADB}" push "${stage}/lib" "${stage}/bin" "${DEVICE_BASE}/" >/dev/null
  "${ADB}" shell "find '${DEVICE_BASE}/bin' -type f ! -name '*.yaml' ! -name '*.xml' -exec chmod 755 {} +" >/dev/null 2>&1 || true
  rm -rf "${stage}"
  echo "[OK] Run on the device with:"
  echo "     adb shell \"cd ${DEVICE_BASE}/bin && $(device_env "${DEVICE_BASE}/lib") ./<program>\""
}

resolve_executable() {
  local arg="$1"
  if [ -f "${arg}" ]; then
    printf '%s\n' "${arg}"
    return 0
  fi
  local dir
  for dir in "${ANDROID_PREFIX}/bin" "${ANDROID_PREFIX}/bin/advanced"; do
    if [ -f "${dir}/${arg}" ]; then
      printf '%s\n' "${dir}/${arg}"
      return 0
    fi
  done
  echo "[ERROR] '${arg}' is neither a file nor a program in ${ANDROID_PREFIX}/bin{,/advanced}" >&2
  return 1
}

case "${MODE}" in
  push)
    push_runtime
    ;;
  deploy)
    [ $# -ge 1 ] || { echo "Usage: $0 ${BACKEND} deploy <executable_path>" >&2; exit 1; }
    exe="$(resolve_executable "$1")"
    remote="$(deploy_executable "${exe}")"
    echo "[OK] Run on the device with:"
    echo "     adb shell \"cd ${remote} && $(device_env "${remote}/lib") ./$(basename "${exe}")\""
    ;;
  run)
    [ $# -ge 1 ] || { echo "Usage: $0 ${BACKEND} run <executable_path|name> [args...]" >&2; exit 1; }
    exe="$(resolve_executable "$1")"
    shift
    remote="$(deploy_executable "${exe}")"
    args=""
    for a in "$@"; do
      args="${args} '${a}'"
    done
    echo "[INFO] Running $(basename "${exe}") on the device (Ctrl+C to stop)"
    # -t allocates a pty so that Ctrl+C reaches the program.
    exec "${ADB}" shell -t "cd '${remote}' && $(device_env "${remote}/lib") ./$(basename "${exe}")${args}"
    ;;
esac
