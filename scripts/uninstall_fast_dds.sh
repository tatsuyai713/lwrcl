#!/usr/bin/env bash
set -euo pipefail

INSTALL_PREFIX="${INSTALL_PREFIX:-/opt/fast-dds}"
GEN_INSTALL_PREFIX="${GEN_INSTALL_PREFIX:-/opt/fast-dds-gen}"
LIBS_INSTALL_PREFIX="${LIBS_INSTALL_PREFIX:-/opt/fast-dds-libs}"

SUDO=""
if [[ "${EUID}" -ne 0 ]] && command -v sudo >/dev/null 2>&1; then
  SUDO="sudo"
fi

echo "[INFO] Removing Fast-DDS installations:"
echo "  - ${INSTALL_PREFIX}"
echo "  - ${GEN_INSTALL_PREFIX}"
echo "  - ${LIBS_INSTALL_PREFIX}"

${SUDO} rm -rf "${INSTALL_PREFIX}" "${GEN_INSTALL_PREFIX}" "${LIBS_INSTALL_PREFIX}"
rm -rf "${HOME}/build-fast-dds" "${HOME}/build-fast-dds-gen"

if [[ -f "${HOME}/.bashrc" ]]; then
  sed -i -e "/fast-dds\/bin/d" -e "/fast-dds\/lib/d" -e "/fast-dds-gen\/bin/d" "${HOME}/.bashrc"
fi

if command -v ldconfig >/dev/null 2>&1; then
  ${SUDO} ldconfig
fi

echo "[OK] Fast-DDS uninstalled."
