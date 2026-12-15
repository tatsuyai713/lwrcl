# shellcheck shell=bash
# ===========================================================================
# android_common.sh - shared settings for lwrcl Android (NDK) builds.
#
# Source this file from a build script after setting LWRCL_ROOT:
#
#   LWRCL_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
#   source "${LWRCL_ROOT}/scripts/android_common.sh"
#   lwrcl_android_parse_args "$@"     # -> LWRCL_ANDROID_BACKEND, LWRCL_ANDROID_ACTION
#   lwrcl_android_setup               # -> NDK, toolchain, prefix, CMake args
#
# Supported backends: fastdds, zenoh
#
# Environment variables (all optional):
#   ANDROID_NDK_HOME / ANDROID_NDK / NDK   Android NDK path (auto-detected if unset:
#                                         newest ndk/<version> of ANDROID_HOME,
#                                         ANDROID_SDK_ROOT, the SDK of adb/sdkmanager
#                                         on PATH, ~/Android/Sdk, ~/android-sdk,
#                                         ~/*/android-sdk, /opt/android-sdk)
#   ANDROID_ABI       arm64-v8a (default), armeabi-v7a or x86_64
#   ANDROID_API       Minimum Android API level (default: 31)
#   BUILD_TYPE        CMake build type (default: Release)
#   ANDROID_ROOT      Root of every Android install (default: /opt/android)
#   ANDROID_PREFIX    Install prefix shared by all Android builds of a backend
#                     (default: ${ANDROID_ROOT}/<backend>/<ABI>,
#                      e.g. /opt/android/fastdds/arm64-v8a, /opt/android/zenoh/arm64-v8a)
#   FAST_DDS_PREFIX   Fast DDS install prefix (default: ANDROID_PREFIX)
#   ZENOH_ANDROID_PREFIX  zenoh-c/zenoh-cpp/lwrcl_cdr install prefix for Android
#                     (default: ANDROID_PREFIX). The desktop ZENOH_PREFIX is
#                     deliberately ignored so host libraries never leak in.
#   IDLC_PREFIX       Host CycloneDDS prefix providing the idlc code generator
#                     (zenoh only, default: /opt/cyclonedds)
#   JOBS              Parallel build jobs (default: number of CPUs)
# ===========================================================================

LWRCL_ANDROID_SUPPORTED_BACKENDS="fastdds zenoh"

lwrcl_android_usage() {
  local script_name="$1"
  cat <<EOF
Usage: ${script_name} [fastdds|zenoh] [arm64-v8a|armeabi-v7a|x86_64] [install|clean] [--api <level>]

  Backend: defaults to \$LWRCL_ANDROID_BACKEND, or fastdds if unset.
           The legacy form '${script_name} [install|clean]' builds fastdds.
  ABI:     arm64-v8a (default) | armeabi-v7a | x86_64 (emulator)
           Also: --abi <abi> or ANDROID_ABI=<abi>.

Environment: ANDROID_NDK_HOME, ANDROID_ABI, ANDROID_API (31),
             ANDROID_ROOT (/opt/android), ANDROID_PREFIX, BUILD_TYPE (Release), JOBS
EOF
}

# Validate a target ABI name: arm64-v8a (default), armeabi-v7a or x86_64.
lwrcl_android_normalize_abi() {
  case "$1" in
    arm64-v8a|armeabi-v7a|x86_64) echo "$1" ;;
    *) return 1 ;;
  esac
}

# Remove ABI/API options from the arguments. Sets ANDROID_ABI / ANDROID_API
# and leaves the other arguments in the array LWRCL_ANDROID_REST_ARGS.
# Accepted: arm64-v8a | x86_64 (bare), --abi <abi>, --abi=<abi>,
# --api <level>, --api=<level>.
lwrcl_android_extract_target_args() {
  LWRCL_ANDROID_REST_ARGS=()
  local abi
  while [ $# -gt 0 ]; do
    case "$1" in
      --abi|--api)
        if [ $# -lt 2 ]; then
          echo "[ERROR] $1 needs a value" >&2
          exit 1
        fi
        if [ "$1" = "--abi" ]; then
          abi="$(lwrcl_android_normalize_abi "$2")" || { echo "[ERROR] Unknown ABI: $2 (use arm64-v8a, armeabi-v7a or x86_64)" >&2; exit 1; }
          ANDROID_ABI="${abi}"
        else
          ANDROID_API="$2"
        fi
        shift 2
        continue
        ;;
      --abi=*)
        abi="$(lwrcl_android_normalize_abi "${1#--abi=}")" || { echo "[ERROR] Unknown ABI: ${1#--abi=} (use arm64-v8a, armeabi-v7a or x86_64)" >&2; exit 1; }
        ANDROID_ABI="${abi}"
        ;;
      --api=*)
        ANDROID_API="${1#--api=}"
        ;;
      *)
        if abi="$(lwrcl_android_normalize_abi "$1")"; then
          ANDROID_ABI="${abi}"
        else
          LWRCL_ANDROID_REST_ARGS+=("$1")
        fi
        ;;
    esac
    shift
  done
  if [ -n "${ANDROID_ABI:-}" ]; then
    ANDROID_ABI="$(lwrcl_android_normalize_abi "${ANDROID_ABI}")" || {
      echo "[ERROR] Unknown ANDROID_ABI: ${ANDROID_ABI} (use arm64-v8a, armeabi-v7a or x86_64)" >&2
      exit 1
    }
  fi
}

# Parse "[backend] [action] [--abi <abi>] [--api <level>]" while staying
# compatible with the legacy "[action]" form.
lwrcl_android_parse_args() {
  LWRCL_ANDROID_BACKEND="${LWRCL_ANDROID_BACKEND:-fastdds}"
  LWRCL_ANDROID_ACTION=""

  lwrcl_android_extract_target_args "$@"
  local arg
  for arg in ${LWRCL_ANDROID_REST_ARGS[@]+"${LWRCL_ANDROID_REST_ARGS[@]}"}; do
    case "${arg}" in
      fastdds|zenoh)
        LWRCL_ANDROID_BACKEND="${arg}"
        ;;
      install|clean)
        LWRCL_ANDROID_ACTION="${arg}"
        ;;
      -h|--help|help)
        lwrcl_android_usage "$(basename "$0")"
        exit 0
        ;;
      *)
        echo "[ERROR] Unknown argument: ${arg}" >&2
        lwrcl_android_usage "$(basename "$0")" >&2
        exit 1
        ;;
    esac
  done
}

# Print the newest NDK found below an SDK root, if any.
_lwrcl_android_newest_ndk_in_sdk() {
  local sdk="$1"
  [ -n "${sdk}" ] && [ -d "${sdk}/ndk" ] || return 1
  local newest
  newest="$(ls -1 "${sdk}/ndk" 2>/dev/null | sort -V | tail -n 1)"
  [ -n "${newest}" ] || return 1
  [ -f "${sdk}/ndk/${newest}/build/cmake/android.toolchain.cmake" ] || return 1
  printf '%s\n' "${sdk}/ndk/${newest}"
}

lwrcl_android_find_ndk() {
  local ndk="${ANDROID_NDK_HOME:-${ANDROID_NDK:-${NDK:-${ANDROID_NDK_ROOT:-}}}}"
  if [ -n "${ndk}" ]; then
    printf '%s\n' "${ndk}"
    return 0
  fi
  local candidates=("${ANDROID_HOME:-}" "${ANDROID_SDK_ROOT:-}")
  # SDK that owns adb / sdkmanager found on PATH.
  local tool tool_path
  for tool in adb sdkmanager; do
    if tool_path="$(command -v "${tool}" 2>/dev/null)"; then
      tool_path="$(readlink -f "${tool_path}" 2>/dev/null || printf '%s' "${tool_path}")"
      candidates+=("$(dirname "$(dirname "${tool_path}")")" \
                   "$(dirname "$(dirname "$(dirname "${tool_path}")")")" \
                   "$(dirname "$(dirname "$(dirname "$(dirname "${tool_path}")")")")")
    fi
  done
  candidates+=("${HOME}/Android/Sdk" "${HOME}/android-sdk" "${HOME}/Library/Android/sdk"
               "/opt/android-sdk" "/usr/lib/android-sdk")
  # One directory level below $HOME, e.g. ~/dev/android-sdk, ~/tools/Android/Sdk
  local d
  for d in "${HOME}"/*/android-sdk "${HOME}"/*/Android/Sdk "${HOME}"/*/android/sdk; do
    [ -d "${d}" ] && candidates+=("${d}")
  done

  local sdk
  for sdk in "${candidates[@]}"; do
    if _lwrcl_android_newest_ndk_in_sdk "${sdk}"; then
      return 0
    fi
  done
  return 1
}

# Map ANDROID_ABI to the Rust target triple and the clang target prefix.
lwrcl_android_abi_triples() {
  case "${ANDROID_ABI}" in
    arm64-v8a)
      LWRCL_ANDROID_RUST_TARGET="aarch64-linux-android"
      LWRCL_ANDROID_CLANG_TARGET="aarch64-linux-android"
      LWRCL_ANDROID_SYSROOT_TRIPLE="aarch64-linux-android"
      ;;
    armeabi-v7a)
      LWRCL_ANDROID_RUST_TARGET="armv7-linux-androideabi"
      LWRCL_ANDROID_CLANG_TARGET="armv7a-linux-androideabi"
      LWRCL_ANDROID_SYSROOT_TRIPLE="arm-linux-androideabi"
      ;;
    x86_64)
      LWRCL_ANDROID_RUST_TARGET="x86_64-linux-android"
      LWRCL_ANDROID_CLANG_TARGET="x86_64-linux-android"
      LWRCL_ANDROID_SYSROOT_TRIPLE="x86_64-linux-android"
      ;;
    x86)
      LWRCL_ANDROID_RUST_TARGET="i686-linux-android"
      LWRCL_ANDROID_CLANG_TARGET="i686-linux-android"
      LWRCL_ANDROID_SYSROOT_TRIPLE="i686-linux-android"
      ;;
    *)
      echo "[ERROR] Unsupported ANDROID_ABI: ${ANDROID_ABI}" >&2
      return 1
      ;;
  esac
}

lwrcl_android_default_jobs() {
  if command -v nproc >/dev/null 2>&1; then
    nproc
  else
    echo 4
  fi
}

# Resolve the NDK, the target settings, the install prefix and the CMake
# arguments shared by every lwrcl Android build.
#
# Outputs:
#   NDK, TOOLCHAIN_FILE, NDK_HOST_TAG, NDK_TOOLCHAIN_BIN, NDK_SYSROOT
#   ANDROID_ABI, ANDROID_API, BUILD_TYPE, JOBS, ANDROID_PREFIX
#   LWRCL_ANDROID_CMAKE_ARGS          toolchain + target arguments
#   LWRCL_ANDROID_BACKEND_CMAKE_ARGS  backend-specific dependency arguments
lwrcl_android_setup() {
  if [[ " ${LWRCL_ANDROID_SUPPORTED_BACKENDS} " != *" ${LWRCL_ANDROID_BACKEND} "* ]]; then
    echo "[ERROR] Unsupported Android backend: ${LWRCL_ANDROID_BACKEND} (use: ${LWRCL_ANDROID_SUPPORTED_BACKENDS})" >&2
    exit 1
  fi

  if ! NDK="$(lwrcl_android_find_ndk)"; then
    echo "[ERROR] Android NDK not found. Set ANDROID_NDK_HOME=/path/to/sdk/ndk/<version>" >&2
    echo "        (or ANDROID_HOME=/path/to/sdk with an installed ndk/ directory)." >&2
    exit 1
  fi
  TOOLCHAIN_FILE="${NDK}/build/cmake/android.toolchain.cmake"
  if [ ! -f "${TOOLCHAIN_FILE}" ]; then
    echo "[ERROR] Android toolchain file not found: ${TOOLCHAIN_FILE}" >&2
    exit 1
  fi

  case "$(uname -s)-$(uname -m)" in
    Linux-x86_64) NDK_HOST_TAG="linux-x86_64" ;;
    Linux-aarch64|Linux-arm64) NDK_HOST_TAG="linux-aarch64" ;;
    Darwin-*) NDK_HOST_TAG="darwin-x86_64" ;;
    *) NDK_HOST_TAG="linux-x86_64" ;;
  esac
  NDK_TOOLCHAIN_BIN="${NDK}/toolchains/llvm/prebuilt/${NDK_HOST_TAG}/bin"
  NDK_SYSROOT="${NDK}/toolchains/llvm/prebuilt/${NDK_HOST_TAG}/sysroot"

  ANDROID_ABI="${ANDROID_ABI:-arm64-v8a}"
  ANDROID_API="${ANDROID_API:-31}"
  if ! [[ "$ANDROID_API" =~ ^[1-9][0-9]{1,2}$ ]] || (( ANDROID_API < 19 )) ||
     [[ "$ANDROID_ABI" != armeabi-v7a && "$ANDROID_API" -lt 21 ]]; then
    echo "[ERROR] Invalid Android API $ANDROID_API for $ANDROID_ABI (minimum 19 for ARMv7, 21 for 64-bit)" >&2
    return 1
  fi
  BUILD_TYPE="${BUILD_TYPE:-Release}"
  JOBS="${JOBS:-$(lwrcl_android_default_jobs)}"
  lwrcl_android_abi_triples || exit 1

  ANDROID_ROOT="${ANDROID_ROOT:-/opt/android}"
  if [ -z "${ANDROID_PREFIX:-}" ]; then
    ANDROID_PREFIX="${ANDROID_ROOT}/${LWRCL_ANDROID_BACKEND}/${ANDROID_ABI}"
  fi
  # "clean" only removes build directories: no prefix creation, no dep checks.
  if [ "${LWRCL_ANDROID_ACTION:-}" = "clean" ]; then
    LWRCL_ANDROID_SKIP_DEP_CHECK=1
  else
    lwrcl_android_ensure_writable_dir "${ANDROID_PREFIX}"
  fi

  LWRCL_ANDROID_CMAKE_ARGS=(
    -DCMAKE_TOOLCHAIN_FILE="${TOOLCHAIN_FILE}"
    -DANDROID_ABI="${ANDROID_ABI}"
    -DANDROID_PLATFORM="android-${ANDROID_API}"
    -DANDROID_STL=c++_shared
    -DCMAKE_BUILD_TYPE="${BUILD_TYPE}"
    -DCMAKE_INSTALL_PREFIX="${ANDROID_PREFIX}"
    -DDDS_BACKEND="${LWRCL_ANDROID_BACKEND}"
    -DLWRCL_INSTALL_PREFIX="${ANDROID_PREFIX}"
  )

  LWRCL_ANDROID_BACKEND_CMAKE_ARGS=()
  if [ "${LWRCL_ANDROID_BACKEND}" = "fastdds" ]; then
    FAST_DDS_PREFIX="${FAST_DDS_PREFIX:-${ANDROID_PREFIX}}"
    if [ "${LWRCL_ANDROID_SKIP_DEP_CHECK:-0}" != "1" ] && \
       [ ! -d "${FAST_DDS_PREFIX}/share/fastdds/cmake" ]; then
      echo "[ERROR] Fast DDS for Android not found in ${FAST_DDS_PREFIX}." >&2
      echo "        Run: ./scripts/install_fast_dds_android.sh --abi ${ANDROID_ABI} --api ${ANDROID_API} --prefix ${FAST_DDS_PREFIX}" >&2
      exit 1
    fi
    LWRCL_ANDROID_BACKEND_CMAKE_ARGS=(
      -DCMAKE_SYSTEM_PREFIX_PATH="${FAST_DDS_PREFIX}"
      -DCMAKE_PREFIX_PATH="${FAST_DDS_PREFIX}"
      -Dfastcdr_DIR="${FAST_DDS_PREFIX}/lib/cmake/fastcdr"
      -Dfastdds_DIR="${FAST_DDS_PREFIX}/share/fastdds/cmake"
      -Dfoonathan_memory_DIR="${FAST_DDS_PREFIX}/lib/foonathan_memory/cmake"
      -Dtinyxml2_DIR="${FAST_DDS_PREFIX}/lib/cmake/tinyxml2"
    )
  elif [ "${LWRCL_ANDROID_BACKEND}" = "zenoh" ]; then
    ZENOH_ANDROID_PREFIX="${ZENOH_ANDROID_PREFIX:-${ANDROID_PREFIX}}"
    if [ "${LWRCL_ANDROID_SKIP_DEP_CHECK:-0}" != "1" ] && \
       [ ! -f "${ZENOH_ANDROID_PREFIX}/lib/cmake/zenohc/zenohcConfig.cmake" ]; then
      echo "[ERROR] zenoh-c for Android not found in ${ZENOH_ANDROID_PREFIX}." >&2
      echo "        Run: ./scripts/install_zenoh_android.sh --abi ${ANDROID_ABI} --api ${ANDROID_API} --prefix ${ZENOH_ANDROID_PREFIX}" >&2
      exit 1
    fi
    LWRCL_ANDROID_BACKEND_CMAKE_ARGS=(
      -DZENOH_PREFIX="${ZENOH_ANDROID_PREFIX}"
      -DCMAKE_PREFIX_PATH="${ZENOH_ANDROID_PREFIX}/lib/cmake"
      -Dzenohc_DIR="${ZENOH_ANDROID_PREFIX}/lib/cmake/zenohc"
      -Dzenohcxx_DIR="${ZENOH_ANDROID_PREFIX}/lib/cmake/zenohcxx"
      -DCycloneDDS_DIR="${ZENOH_ANDROID_PREFIX}/lib/cmake/CycloneDDS"
      -DCycloneDDS-CXX_DIR="${ZENOH_ANDROID_PREFIX}/lib/cmake/CycloneDDS-CXX"
    )
  fi

  export ANDROID_NDK_HOME="${NDK}"
  echo "[INFO] Android build: backend=${LWRCL_ANDROID_BACKEND} abi=${ANDROID_ABI} api=${ANDROID_API} type=${BUILD_TYPE}"
  echo "[INFO]   NDK:    ${NDK}"
  echo "[INFO]   prefix: ${ANDROID_PREFIX}"
}

# Create a directory and make sure the current user can write it. When sudo
# is needed (e.g. under /opt), the whole ANDROID_ROOT (default /opt/android)
# is handed to the current user once, so later ABIs/backends need no sudo.
lwrcl_android_ensure_writable_dir() {
  local dir="$1"
  if mkdir -p "${dir}" 2>/dev/null && [ -w "${dir}" ]; then
    return 0
  fi
  local owned_root="${dir}"
  local root="${ANDROID_ROOT:-/opt/android}"
  case "${dir}" in
    "${root}"|"${root}"/*) owned_root="${root}" ;;
  esac
  if ! command -v sudo >/dev/null 2>&1; then
    echo "[ERROR] Cannot create or write ${dir} (and sudo is not available)." >&2
    exit 1
  fi
  if ! sudo -n true 2>/dev/null && [ ! -t 0 ]; then
    echo "[ERROR] ${dir} needs sudo once, but no terminal is available for the password." >&2
    echo "        Run once:  sudo mkdir -p ${owned_root} && sudo chown -R $(id -un):$(id -gn) ${owned_root}" >&2
    exit 1
  fi
  echo "[INFO] Giving ${owned_root} to $(id -un) (sudo, one time only)"
  sudo mkdir -p "${dir}"
  sudo chown -R "$(id -u):$(id -g)" "${owned_root}"
}

# Put the host fastddsgen on PATH (used to generate the Fast DDS data types).
# Looks at FASTDDS_GEN_BIN / FASTDDS_GEN_PREFIX, PATH, then /opt/fast-dds-gen.
lwrcl_android_setup_fastddsgen() {
  local configured="${FASTDDS_GEN_BIN:-${FASTDDS_GEN_PREFIX:-}}"
  local candidate=""
  if [ -n "${configured}" ]; then
    if [ -x "${configured}" ] && [ ! -d "${configured}" ]; then
      candidate="${configured}"
    elif [ -x "${configured}/bin/fastddsgen" ]; then
      candidate="${configured}/bin/fastddsgen"
    fi
  fi
  if [ -z "${candidate}" ] && command -v fastddsgen >/dev/null 2>&1; then
    candidate="$(command -v fastddsgen)"
  fi
  if [ -z "${candidate}" ] && [ -x /opt/fast-dds-gen/bin/fastddsgen ]; then
    candidate="/opt/fast-dds-gen/bin/fastddsgen"
  fi
  if [ -z "${candidate}" ]; then
    echo "[ERROR] fastddsgen not found (looked in FASTDDS_GEN_BIN/FASTDDS_GEN_PREFIX, PATH, /opt/fast-dds-gen/bin)." >&2
    echo "        Install it with ./scripts/install_fast_dds_gen.sh" >&2
    exit 1
  fi
  export PATH="$(dirname "${candidate}"):${PATH}"
  echo "[INFO]   fastddsgen: ${candidate}"
}

# Path of libc++_shared.so for the selected ABI (needed next to any binary
# or APK that uses ANDROID_STL=c++_shared).
lwrcl_android_libcxx_shared() {
  local candidate="${NDK_SYSROOT}/usr/lib/${LWRCL_ANDROID_SYSROOT_TRIPLE}/libc++_shared.so"
  if [ -f "${candidate}" ]; then
    printf '%s\n' "${candidate}"
    return 0
  fi
  return 1
}
