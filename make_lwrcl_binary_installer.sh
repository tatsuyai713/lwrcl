#!/usr/bin/env bash
set -euo pipefail

CURRENT="$(pwd)"
BINARY_PATH="${1:-}"

if [[ -z "$BINARY_PATH" || ! -f "$BINARY_PATH" ]]; then
    echo "Usage: $0 <binary_path>" >&2
    exit 1
fi

FILE_NAME="$(basename "$BINARY_PATH")"
WORK_DIR="$(mktemp -d)"
trap 'rm -rf "${WORK_DIR}"' EXIT

DEP_DIR="${WORK_DIR}/payload"
mkdir -p "${DEP_DIR}/bin" "${DEP_DIR}/lib" "${DEP_DIR}/etc"

cp "$BINARY_PATH" "${DEP_DIR}/bin/"
DIR_PATH="$(dirname "$BINARY_PATH")"
if [[ -d "${DIR_PATH}/config" ]]; then
    cp -rf "${DIR_PATH}/config" "${DEP_DIR}/bin/"
fi

# Bundle non-system shared libraries only; never overwrite core system libc/loader libs
ldd "$BINARY_PATH" | awk '/=>/ {print $3}' | grep -v '^(' | while IFS= read -r lib; do
    [[ -n "$lib" && -f "$lib" ]] || continue
    base_lib="$(basename "$lib")"
    case "$base_lib" in
        libc.so*|libm.so*|libdl.so*|librt.so*|libpthread.so*|libresolv.so*|ld-linux*.so*|linux-vdso*.so*)
            continue
            ;;
    esac
    cp -L "$lib" "${DEP_DIR}/lib/"
done

tar czf "${WORK_DIR}/package.tar.gz" -C "${DEP_DIR}" .

INSTALL_FILES=()
while IFS= read -r -d '' file; do
    INSTALL_FILES+=("$(basename "$file")")
done < <(find "${DEP_DIR}/bin" -mindepth 1 -maxdepth 1 -print0)

LIB_FILES=()
while IFS= read -r -d '' file; do
    LIB_FILES+=("$(basename "$file")")
done < <(find "${DEP_DIR}/lib" -mindepth 1 -maxdepth 1 -print0)

INSTALLER_SCRIPT="${WORK_DIR}/installer_script.sh"
cat > "${INSTALLER_SCRIPT}" << 'EOF'
#!/usr/bin/env bash
set -euo pipefail
declare -a BIN_FILES=()
declare -a LIB_FILES=()
EOF

{
    echo 'BIN_FILES=('
    for file in "${INSTALL_FILES[@]}"; do
        printf '    %q\n' "$file"
    done
    echo ')'
    echo 'LIB_FILES=('
    for file in "${LIB_FILES[@]}"; do
        printf '    %q\n' "$file"
    done
    echo ')'
} >> "${INSTALLER_SCRIPT}"

cat >> "${INSTALLER_SCRIPT}" << 'EOF'
install_pkg() {
    sudo mkdir -p /opt/lwrcl/bin /opt/lwrcl/lib
    local tmp_dir
    tmp_dir="$(mktemp -d)"
    trap 'rm -rf "${tmp_dir}"' RETURN
    local archive_offset
    archive_offset="$(awk '/^__ARCHIVE_BELOW__/ {print NR + 1; exit 0;}' "$0")"
    tail -n +"${archive_offset}" "$0" | tar xzf - -C "${tmp_dir}"
    for file in "${BIN_FILES[@]}"; do
        sudo cp -r "${tmp_dir}/bin/${file}" /opt/lwrcl/bin/
    done
    for file in "${LIB_FILES[@]}"; do
        sudo cp -r "${tmp_dir}/lib/${file}" /opt/lwrcl/lib/
    done
    sudo ldconfig
    echo "Installation completed."
}

uninstall_pkg() {
    for file in "${BIN_FILES[@]}"; do
        sudo rm -rf "/opt/lwrcl/bin/${file}"
    done
    for file in "${LIB_FILES[@]}"; do
        sudo rm -rf "/opt/lwrcl/lib/${file}"
    done
    sudo ldconfig
    echo "Uninstallation completed."
}

case "${1:-}" in
    install)
        install_pkg
        ;;
    uninstall)
        uninstall_pkg
        ;;
    *)
        echo "Usage: $0 {install|uninstall}" >&2
        exit 1
        ;;
esac

exit 0
__ARCHIVE_BELOW__
EOF

cat "${WORK_DIR}/package.tar.gz" >> "${INSTALLER_SCRIPT}"
chmod +x "${INSTALLER_SCRIPT}"
mv "${INSTALLER_SCRIPT}" "${CURRENT}/${FILE_NAME}_installer"

echo "Self-extracting installer created: ${CURRENT}/${FILE_NAME}_installer"
echo "Run ./${FILE_NAME}_installer install to install the binary."
