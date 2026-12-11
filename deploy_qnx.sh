#!/usr/bin/env bash
set -euo pipefail

QNX_IP="${QNX_IP:-192.168.23.4}"
QNX_USER="${QNX_USER:-qnxuser}"
QNX_REMOTE_BASE="${QNX_REMOTE_BASE:-/data/home/${QNX_USER}/qnx}"

if [ "$#" -ne 2 ]; then
  echo "Usage: $0 <executable_path> <qnx_sdp_path>"
  echo "Env vars: QNX_IP (default: ${QNX_IP}), QNX_USER (default: ${QNX_USER}), QNX_SSH_PASSWORD (optional, uses SSH keys if unset)"
  exit 1
fi

executable_path="$1"
qnx_sdp_path="$2"

if [ ! -f "$executable_path" ]; then
  echo "[ERROR] Executable not found: $executable_path" >&2
  exit 1
fi

WORK_DIR="$(mktemp -d)"
trap 'rm -rf "${WORK_DIR}"' EXIT

destination_folder="${WORK_DIR}/deploy_files"
batch_file="${WORK_DIR}/deploy_qnx_batchfile"
mkdir -p "$destination_folder"

search_folders=(
  "/opt/qnx/fast-dds/aarch64le/usr/lib"
  "/opt/qnx/fast-dds-libs"
  "${qnx_sdp_path}/target/qnx/aarch64le"
)

copy_dep() {
  local file="$1"
  if [ -L "$file" ]; then
    cp -vP "$file" "$destination_folder/"
    local realfile
    realfile="$(readlink -f "$file")"
    if [ -f "$realfile" ]; then
      cp -v "$realfile" "$destination_folder/"
    fi
  else
    cp -v "$file" "$destination_folder/"
  fi
}

mapfile -t dependencies < <(objdump -p "$executable_path" | awk '/NEEDED/ {print $2}')
printf '%s\n' "${dependencies[@]}"

for dep in "${dependencies[@]}"; do
  [ -n "$dep" ] || continue
  for folder in "${search_folders[@]}"; do
    [ -d "$folder" ] || continue
    while IFS= read -r -d '' found_file; do
      copy_dep "$found_file"
    done < <(find "$folder" -name "$dep" -print0)
  done
done

execution_file="$(basename "$executable_path")"
if [ -z "$execution_file" ] || [ "$execution_file" = "." ] || [ "$execution_file" = ".." ]; then
  echo "[ERROR] Invalid executable basename: $execution_file" >&2
  exit 1
fi

{
  echo "cd \"${QNX_REMOTE_BASE}/${execution_file}\""
  echo "put \"${executable_path}\""
  if [ -f "./fastdds.xml" ]; then
    echo "put \"./fastdds.xml\""
  fi
  while IFS= read -r -d '' dep_file; do
    echo "put \"${dep_file}\""
  done < <(find "$destination_folder" \( -type f -o -type l \) -print0)
} > "$batch_file"

folder_path="$(dirname "$executable_path")"
config_dir="${folder_path}/config"
if [ -d "$config_dir" ]; then
  {
    echo "-mkdir config"
    echo "cd config"
    while IFS= read -r -d '' cfg_file; do
      echo "put \"${cfg_file}\""
    done < <(find "$config_dir" \( -type f -o -type l \) -print0)
  } >> "$batch_file"
fi

run_ssh() {
  if [ -n "${QNX_SSH_PASSWORD:-}" ]; then
    SSHPASS="${QNX_SSH_PASSWORD}" sshpass -e ssh "${QNX_USER}@${QNX_IP}" "$@"
  else
    ssh "${QNX_USER}@${QNX_IP}" "$@"
  fi
}

run_sftp() {
  if [ -n "${QNX_SSH_PASSWORD:-}" ]; then
    SSHPASS="${QNX_SSH_PASSWORD}" sshpass -e sftp -oBatchMode=no -b "$batch_file" "${QNX_USER}@${QNX_IP}:${QNX_REMOTE_BASE}/"
  else
    sftp -b "$batch_file" "${QNX_USER}@${QNX_IP}:${QNX_REMOTE_BASE}/"
  fi
}

run_ssh "rm -rf \"${QNX_REMOTE_BASE}/${execution_file}\" && mkdir -p \"${QNX_REMOTE_BASE}/${execution_file}\""
run_sftp
