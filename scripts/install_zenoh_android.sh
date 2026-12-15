#!/usr/bin/env bash
# ===========================================================================
# install_zenoh_android.sh - Cross-build the zenoh backend dependencies for
#                            Android with the NDK:
#
#   1. zenoh-c  (Rust, cross-compiled with cargo + NDK clang as linker)
#   2. zenoh-cpp (header-only C++ API)
#   3. lwrcl_cdr (standalone CDR library from cyclonedds-cxx) + stub
#      CycloneDDS CMake configs used by the data type build
#
# Everything is installed into one prefix (default: /opt/android/zenoh/<ABI>),
# which build_{libraries,data_types,lwrcl,apps}_android.sh zenoh then use.
#
# Host requirements: Rust (rustup + cargo), CMake, git, Android NDK r23+.
# ===========================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LWRCL_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
# shellcheck source=android_common.sh
source "${SCRIPT_DIR}/android_common.sh"

ZENOH_C_COMMIT="${ZENOH_C_COMMIT:-b8df2bb0bca17c14cf2a7b4813199af9f92f101a}"
ZENOH_CPP_COMMIT="${ZENOH_CPP_COMMIT:-1e343e61b92a73af3bc247c178214bcc1042c34c}"
ZENOH_C_SRC="${ZENOH_C_SRC:-}"
ZENOH_CPP_SRC="${ZENOH_CPP_SRC:-}"
CYCLONEDDS_CXX_SRC="${CYCLONEDDS_CXX_SRC:-}"
# Extra cargo features for zenoh-c. Shared memory and the serial transport
# are not enabled by default on Android.
ZENOHC_ANDROID_CARGO_FLAGS="${ZENOHC_ANDROID_CARGO_FLAGS:-}"
BUILD_DIR="${ZENOH_ANDROID_BUILD_DIR:-${LWRCL_ROOT}/zenoh_build_android}"
FORCE_REINSTALL="OFF"
DO_CLEAN="OFF"

usage() {
  cat <<EOF
Usage: $(basename "$0") [OPTIONS] [clean]

Options:
  --prefix <path>          Install prefix (default: /opt/android/zenoh/<ABI>)
  --abi <target>           arm64-v8a (default) | armeabi-v7a | x86_64
                           (the target can also be given as a bare argument)
  --api <level>            Minimum Android API level (default: 31)
  --ndk <path>             Android NDK path (default: \$ANDROID_NDK_HOME or auto-detect)
  --build-dir <path>       Source/build directory (default: <repo>/zenoh_build_android)
  --jobs <N>               Parallel build jobs (default: number of CPUs)
  --zenoh-c-src <path>     Use an existing zenoh-c checkout (no clone/checkout)
  --zenoh-cpp-src <path>   Use an existing zenoh-cpp checkout (no clone/checkout)
  --cyclonedds-cxx-src <p> Use an existing cyclonedds-cxx checkout for lwrcl_cdr
  --cargo-flags "<flags>"  Extra cargo flags for zenoh-c, e.g. "--features=shared-memory"
  --force                  Rebuild even if the prefix already has everything
  --help                   Show this help message

Positional:
  clean                    Remove the build directory and exit
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --prefix) ANDROID_PREFIX="$2"; shift 2 ;;
    --abi) ANDROID_ABI="$(lwrcl_android_normalize_abi "$2")" || { echo "[ERROR] Unknown ABI: $2 (use arm64-v8a, armeabi-v7a or x86_64)" >&2; exit 1; }; shift 2 ;;
    arm64-v8a|armeabi-v7a|x86_64) ANDROID_ABI="$(lwrcl_android_normalize_abi "$1")"; shift ;;
    --api) ANDROID_API="$2"; shift 2 ;;
    --ndk) ANDROID_NDK_HOME="$2"; shift 2 ;;
    --build-dir) BUILD_DIR="$2"; shift 2 ;;
    --jobs) JOBS="$2"; shift 2 ;;
    --zenoh-c-src) ZENOH_C_SRC="$2"; shift 2 ;;
    --zenoh-cpp-src) ZENOH_CPP_SRC="$2"; shift 2 ;;
    --cyclonedds-cxx-src) CYCLONEDDS_CXX_SRC="$2"; shift 2 ;;
    --cargo-flags) ZENOHC_ANDROID_CARGO_FLAGS="$2"; shift 2 ;;
    --force) FORCE_REINSTALL="ON"; shift ;;
    --help|-h) usage; exit 0 ;;
    clean) DO_CLEAN="ON"; shift ;;
    *) echo "[ERROR] Unknown argument: $1" >&2; usage >&2; exit 1 ;;
  esac
done

if [[ "${DO_CLEAN}" == "ON" ]]; then
  rm -rf "${BUILD_DIR}"
  echo "[OK] Cleaned build directory: ${BUILD_DIR}"
  exit 0
fi

LWRCL_ANDROID_BACKEND="zenoh"
# zenoh-c is what this script installs, so skip the "is it installed" check.
LWRCL_ANDROID_SKIP_DEP_CHECK=1
lwrcl_android_setup
BUILD_TYPE="Release"

if (( ANDROID_API < 24 )) && [[ -z "$ZENOHC_ANDROID_CARGO_FLAGS" ]]; then
  ZENOHC_ANDROID_CARGO_FLAGS="--no-default-features;--features=transport_tcp"
fi
stamp="${ANDROID_PREFIX}/.zenoh-android-target"
target_id="${ANDROID_ABI}:${ANDROID_API}:${ZENOH_C_COMMIT}:${ZENOH_CPP_COMMIT}:${ZENOHC_ANDROID_CARGO_FLAGS}"
if [[ "${FORCE_REINSTALL}" != "ON" && -f "$stamp" && "$(cat "$stamp")" == "$target_id" ]] \
   && [[ -f "${ANDROID_PREFIX}/include/zenoh.hxx" ]] \
   && [[ -f "${ANDROID_PREFIX}/lib/libzenohc.so" ]] \
   && [[ -f "${ANDROID_PREFIX}/lib/liblwrcl_cdr.a" ]] \
   && [[ -f "${ANDROID_PREFIX}/lib/cmake/CycloneDDS/CycloneDDSConfig.cmake" ]]; then
  echo "[INFO] zenoh for Android (${ANDROID_ABI}) already installed at ${ANDROID_PREFIX}. Skipping (use --force to rebuild)."
  exit 0
fi

rm -f "$stamp"
if [[ -d "${HOME}/.cargo/bin" ]]; then
  export PATH="${HOME}/.cargo/bin:${PATH}"
fi
if ! command -v cargo >/dev/null 2>&1; then
  echo "[ERROR] cargo/rustc not found. Install the Rust toolchain (https://rustup.rs) first." >&2
  exit 1
fi

# These API levels have no new native symbols and share an NDK sysroot.
clang_api="$ANDROID_API"
case "$clang_api" in 20) clang_api=19 ;; 25) clang_api=24 ;; esac
CLANG="${NDK_TOOLCHAIN_BIN}/${LWRCL_ANDROID_CLANG_TARGET}${clang_api}-clang"
if [[ ! -x "${CLANG}" ]]; then
  echo "[ERROR] NDK clang wrapper not found: ${CLANG}" >&2
  echo "        Check ANDROID_API (${ANDROID_API}) against the API levels supported by this NDK." >&2
  exit 1
fi

TOOLCHAIN_ARGS=(
  -DCMAKE_TOOLCHAIN_FILE="${TOOLCHAIN_FILE}"
  -DANDROID_ABI="${ANDROID_ABI}"
  -DANDROID_PLATFORM="android-${ANDROID_API}"
  -DANDROID_STL=c++_shared
  -DCMAKE_BUILD_TYPE="${BUILD_TYPE}"
)

mkdir -p "${BUILD_DIR}"
BUILD_DIR="$(cd "${BUILD_DIR}" && pwd)"

# Clone a repository at a commit unless a source directory was given.
prepare_source() {
  local name="$1" url="$2" commit="$3" given="$4"
  if [[ -n "${given}" ]]; then
    (cd "${given}" && pwd)
    return 0
  fi
  local dir="${BUILD_DIR}/${name}"
  if [[ ! -d "${dir}/.git" ]]; then
    rm -rf "${dir}"
    git clone "${url}" "${dir}" >&2 || return 1
  fi
  if [[ "$(git -C "${dir}" rev-parse HEAD)" != "${commit}" ]]; then
    git -C "${dir}" fetch origin >&2 || true
    git -C "${dir}" checkout "${commit}" >&2 || return 1
  fi
  printf '%s\n' "${dir}"
}

# ---------------------------------------------------------------------------
# 1. zenoh-c (Rust) for the Android target
# ---------------------------------------------------------------------------
echo "=== zenoh-c for Android (${LWRCL_ANDROID_RUST_TARGET}, API ${ANDROID_API}) ==="
ZENOH_C_DIR="$(prepare_source zenoh-c https://github.com/eclipse-zenoh/zenoh-c.git "${ZENOH_C_COMMIT}" "${ZENOH_C_SRC}")" || {
  echo "[ERROR] Failed to fetch the source (git clone/checkout); check the network connection." >&2
  exit 1
}

if command -v rustup >/dev/null 2>&1; then
  # Run inside the source tree so a pinned rust-toolchain.toml is honoured.
  (cd "${ZENOH_C_DIR}" && rustup target add "${LWRCL_ANDROID_RUST_TARGET}")
else
  echo "[WARN] rustup not found; assuming the Rust std for ${LWRCL_ANDROID_RUST_TARGET} is installed." >&2
fi

RUST_TARGET_UPPER="$(printf '%s' "${LWRCL_ANDROID_RUST_TARGET}" | tr '[:lower:]-' '[:upper:]_')"
RUST_TARGET_LOWER="$(printf '%s' "${LWRCL_ANDROID_RUST_TARGET}" | tr '-' '_')"

# Linker and C toolchain for cargo and for build scripts of -sys crates.
export "CARGO_TARGET_${RUST_TARGET_UPPER}_LINKER=${CLANG}"
export "CC_${RUST_TARGET_LOWER}=${CLANG}"
export "CXX_${RUST_TARGET_LOWER}=${CLANG}++"
export "AR_${RUST_TARGET_LOWER}=${NDK_TOOLCHAIN_BIN}/llvm-ar"
export "RANLIB_${RUST_TARGET_LOWER}=${NDK_TOOLCHAIN_BIN}/llvm-ranlib"

# Give libzenohc.so a SONAME so that DT_NEEDED entries stay portable, and
# align 64-bit libraries to 16 KB pages (required on recent Android devices).
source "${SCRIPT_DIR}/android_zenoh_flags.sh"
lwrcl_android_zenoh_flags "${BUILD_DIR}"
export "CARGO_TARGET_${RUST_TARGET_UPPER}_RUSTFLAGS=${ZENOHC_RUSTFLAGS}"

ZENOH_C_BUILD="${ZENOH_C_DIR}/build-android-${ANDROID_ABI}"
rm -rf "${ZENOH_C_BUILD}"
cmake -S "${ZENOH_C_DIR}" -B "${ZENOH_C_BUILD}" \
  "${TOOLCHAIN_ARGS[@]}" \
  -DCMAKE_INSTALL_PREFIX="${ANDROID_PREFIX}" \
  -DBUILD_TESTING=OFF \
  -DZENOHC_CUSTOM_TARGET="${LWRCL_ANDROID_RUST_TARGET}" \
  -DZENOHC_BUILD_WITH_UNSTABLE_API=TRUE \
  -DZENOHC_CARGO_FLAGS="${ZENOHC_ANDROID_CARGO_FLAGS}"
cmake --build "${ZENOH_C_BUILD}" --target install -j "${JOBS}"

if [[ ! -f "${ANDROID_PREFIX}/lib/libzenohc.so" ]]; then
  echo "[ERROR] zenoh-c install did not produce ${ANDROID_PREFIX}/lib/libzenohc.so" >&2
  exit 1
fi

# ---------------------------------------------------------------------------
# 2. zenoh-cpp (header only)
# ---------------------------------------------------------------------------
echo "=== zenoh-cpp headers ==="
ZENOH_CPP_DIR="$(prepare_source zenoh-cpp https://github.com/eclipse-zenoh/zenoh-cpp.git "${ZENOH_CPP_COMMIT}" "${ZENOH_CPP_SRC}")" || {
  echo "[ERROR] Failed to fetch the source (git clone/checkout); check the network connection." >&2
  exit 1
}
ZENOH_CPP_BUILD="${ZENOH_CPP_DIR}/build-android-${ANDROID_ABI}"
rm -rf "${ZENOH_CPP_BUILD}"
# Generate package metadata with the target pointer width.
cmake -S "${ZENOH_CPP_DIR}" -B "${ZENOH_CPP_BUILD}" \
  "${TOOLCHAIN_ARGS[@]}" \
  -DCMAKE_INSTALL_PREFIX="${ANDROID_PREFIX}" \
  -DZENOHCXX_ZENOHC=OFF
cmake --build "${ZENOH_CPP_BUILD}" --target install -j "${JOBS}"

# ---------------------------------------------------------------------------
# 3. Standalone CDR library for the Android target
# ---------------------------------------------------------------------------
echo "=== lwrcl_cdr for Android (${ANDROID_ABI}) ==="
CDR_ARGS=(--prefix "${ANDROID_PREFIX}" --build-dir "${BUILD_DIR}/cdr-${ANDROID_ABI}" --jobs "${JOBS}")
if [[ -n "${CYCLONEDDS_CXX_SRC}" ]]; then
  CDR_ARGS+=(--src "${CYCLONEDDS_CXX_SRC}")
fi
"${SCRIPT_DIR}/install_lwrcl_cdr.sh" "${CDR_ARGS[@]}" -- "${TOOLCHAIN_ARGS[@]}"

# ---------------------------------------------------------------------------
# Sanity check
# ---------------------------------------------------------------------------
READELF="${NDK_TOOLCHAIN_BIN}/llvm-readelf"
if [[ -x "${READELF}" ]]; then
  echo "=== libzenohc.so ==="
  "${READELF}" -h "${ANDROID_PREFIX}/lib/libzenohc.so" | grep -E "Class|Machine" || true
  if ! "${READELF}" -d "${ANDROID_PREFIX}/lib/libzenohc.so" | grep -q "SONAME"; then
    echo "[WARN] libzenohc.so has no SONAME; apps may record an absolute path in DT_NEEDED." >&2
  fi
fi

echo ""
echo "=== zenoh for Android installed ==="
echo "  ABI / API:      ${ANDROID_ABI} / ${ANDROID_API}"
echo "  Install prefix: ${ANDROID_PREFIX}"
echo "  Next:"
echo "    ANDROID_ABI=${ANDROID_ABI} ANDROID_API=${ANDROID_API} ANDROID_PREFIX=${ANDROID_PREFIX} ./build_all_android.sh zenoh"

printf '%s\n' "$target_id" > "$stamp"
