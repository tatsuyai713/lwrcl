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
# 3. Standalone CDR library (lwrcl_cdr) extracted from cyclonedds-cxx
# ---------------------------------------------------------------------------
echo "=== Building standalone CDR library (cyclonedds-cxx ${CYCLONEDDS_CXX_TAG}) ==="
"${SCRIPT_DIR}/install_lwrcl_cdr.sh" \
  --prefix "${INSTALL_PREFIX}" \
  --build-dir "${BUILD_DIR}/cdr" \
  --tag "${CYCLONEDDS_CXX_TAG}" \
  --jobs "${JOBS}"

rm -rf "${BUILD_DIR}"

echo ""
echo "=== zenoh-c + zenoh-cpp + CDR installation complete ==="
echo "  Install prefix: ${INSTALL_PREFIX}"
echo "  Headers:        ${INSTALL_PREFIX}/include/zenoh.hxx"
echo "  Libraries:      ${INSTALL_PREFIX}/lib/libzenohc.so, ${INSTALL_PREFIX}/lib/liblwrcl_cdr.a"
