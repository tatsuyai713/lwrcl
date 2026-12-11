#!/usr/bin/env bash
set -euo pipefail

FAST_DDS_GEN_TAG="4.3.1"
INSTALL_PREFIX="/opt/fast-dds-gen"
BUILD_DIR="${HOME}/build-fast-dds-gen"
SKIP_SYSTEM_DEPS="OFF"
FORCE_REINSTALL="OFF"

usage() {
  cat <<EOF
Usage: $(basename "$0") [OPTIONS]

Options:
  --prefix <path>       Install prefix (default: ${INSTALL_PREFIX})
  --tag <version>       Fast-DDS-Gen version (default: ${FAST_DDS_GEN_TAG})
  --build-dir <path>    Build directory (default: \${HOME}/build-fast-dds-gen)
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
      FAST_DDS_GEN_TAG="$2"
      shift 2
      ;;
    --build-dir)
      BUILD_DIR="$2"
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

if [[ "${FORCE_REINSTALL}" != "ON" ]] && [[ -x "${INSTALL_PREFIX}/bin/fastddsgen" ]]; then
  echo "[INFO] Fast-DDS-Gen already installed at ${INSTALL_PREFIX}. Skipping (use --force to reinstall)."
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

if [[ "${SKIP_SYSTEM_DEPS}" != "ON" ]]; then
  if command -v apt-get >/dev/null 2>&1; then
    if ! dpkg -l | grep -qw openjdk-17-jdk; then
      ${SUDO} apt-get update -qq
      ${SUDO} apt-get install -y --no-install-recommends openjdk-17-jdk-headless git wget unzip
    fi
  elif command -v brew >/dev/null 2>&1; then
    brew update
    brew install openjdk@17 git wget unzip || true
  fi
fi

if [[ "$(uname -s)" == "Darwin" ]]; then
  if /usr/libexec/java_home -v 17 >/dev/null 2>&1; then
    export JAVA_HOME="$(/usr/libexec/java_home -v 17)"
  else
    BREW_PREFIX="$(brew --prefix 2>/dev/null || true)"
    if [[ -d "${BREW_PREFIX}/opt/openjdk@17/libexec/openjdk.jdk/Contents/Home" ]]; then
      export JAVA_HOME="${BREW_PREFIX}/opt/openjdk@17/libexec/openjdk.jdk/Contents/Home"
    fi
  fi
else
  if [[ -d /usr/lib/jvm/java-17-openjdk-amd64 ]]; then
    export JAVA_HOME="/usr/lib/jvm/java-17-openjdk-amd64"
  elif [[ -d /usr/lib/jvm/java-17-openjdk-arm64 ]]; then
    export JAVA_HOME="/usr/lib/jvm/java-17-openjdk-arm64"
  elif command -v java >/dev/null 2>&1; then
    export JAVA_HOME="$(dirname "$(dirname "$(readlink -f "$(command -v java)")")")"
  fi
fi
export PATH="${JAVA_HOME}/bin:${PATH}"

rm -rf "${BUILD_DIR}"
mkdir -p "${BUILD_DIR}"
cd "${BUILD_DIR}"

${SUDO} rm -rf "${INSTALL_PREFIX}"
${SUDO} mkdir -p "${INSTALL_PREFIX}"
git clone --recursive -b "v${FAST_DDS_GEN_TAG}" --depth 1 https://github.com/eProsima/Fast-DDS-Gen.git fast-dds-gen
cd fast-dds-gen

# Use the bundled Gradle wrapper shipped with Fast-DDS-Gen v4
./gradlew --no-daemon assemble

if [[ ! -f "share/fastddsgen/java/fastddsgen.jar" ]]; then
  echo "[ERROR] Gradle did not produce share/fastddsgen/java/fastddsgen.jar." >&2
  exit 1
fi

${SUDO} env \
  "JAVA_HOME=${JAVA_HOME}" \
  "PATH=${PATH}" \
  ./gradlew --no-daemon install --install_path="${INSTALL_PREFIX}"

if [[ ! -x "${INSTALL_PREFIX}/bin/fastddsgen" ]] || [[ ! -f "${INSTALL_PREFIX}/share/fastddsgen/java/fastddsgen.jar" ]]; then
  echo "[ERROR] Fast-DDS-Gen install failed under ${INSTALL_PREFIX}." >&2
  exit 1
fi

# Update shell startup file with tool paths.
if [[ "$(uname -s)" == "Darwin" ]]; then
  SHELL_RC="${HOME}/.zshrc"
  sed -i '' -e "/export PATH=.*fast-dds-gen\/bin/d" "${SHELL_RC}" 2>/dev/null || true
else
  SHELL_RC="${HOME}/.bashrc"
  sed -i -e "/export PATH=.*fast-dds-gen\/bin/d" "${SHELL_RC}" 2>/dev/null || true
fi
echo "export PATH=\"\$PATH:${INSTALL_PREFIX}/bin\"" >> "${SHELL_RC}"

echo "[OK] Installed Fast-DDS-Gen v${FAST_DDS_GEN_TAG} to ${INSTALL_PREFIX}"
