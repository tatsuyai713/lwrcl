#!/bin/bash
set -euo pipefail

##############################################################################
# build_all.sh — Build libraries, data_types, and lwrcl in one shot
#
# Usage:
#   ./build_all.sh <native|fastdds|cyclonedds|rtidds|vsomeip|adaptive-autosar> [install|clean]
#
# Examples:
#   ./build_all.sh fastdds install              # Build & install everything (FastDDS)
#   ./build_all.sh cyclonedds install             # Build & install everything (CycloneDDS)
#   ./build_all.sh rtidds install                 # Build & install everything (RTI Connext DDS)
#   ./build_all.sh vsomeip install                # Build & install everything (vsomeip)
#   ./build_all.sh adaptive-autosar install       # Build & install everything (Adaptive AUTOSAR)
#   ./build_all.sh fastdds                        # Build only (no install)
#   ./build_all.sh cyclonedds clean               # Clean all build directories
##############################################################################

BACKEND="${1:-}"
ACTION="${2:-}"

if [ "$BACKEND" != "native" ] && [ "$BACKEND" != "fastdds" ] && [ "$BACKEND" != "cyclonedds" ] && [ "$BACKEND" != "rtidds" ] && [ "$BACKEND" != "vsomeip" ] && [ "$BACKEND" != "zenoh" ] && [ "$BACKEND" != "adaptive-autosar" ]; then
    echo "Usage: $0 <native|fastdds|cyclonedds|rtidds|vsomeip|zenoh|adaptive-autosar> [install|clean]"
    exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Build order: libraries → data_types → lwrcl → apps
# Each step (libraries/data_types/lwrcl) installs into LWRCL_PREFIX so the
# subsequent step can link against it; when ACTION is empty, apps builds only.
if [ "$ACTION" = "clean" ]; then
    STEP_ACTION="clean"
elif [ "$ACTION" = "install" ]; then
    STEP_ACTION="install"
else
    STEP_ACTION="build-only"
fi

STEPS=("build_libraries.sh" "build_data_types.sh" "build_lwrcl.sh" "build_apps.sh")
LABELS=("libraries" "data_types" "lwrcl" "apps")

FAILED=0
for i in "${!STEPS[@]}"; do
    LABEL="${LABELS[$i]}"
    SCRIPT="${SCRIPT_DIR}/${STEPS[$i]}"
    CUR_ACTION="$STEP_ACTION"
    if [ "$STEP_ACTION" = "build-only" ]; then
        if [ "$LABEL" = "apps" ]; then
            CUR_ACTION=""
        else
            CUR_ACTION="install"
        fi
    fi

    echo "========================================"
    echo "  [$(( i + 1 ))/${#STEPS[@]}] ${LABEL}  (${BACKEND}${CUR_ACTION:+ $CUR_ACTION})"
    echo "========================================"

    if ! bash "$SCRIPT" "$BACKEND" "$CUR_ACTION"; then
        echo "ERROR: ${LABEL} failed."
        FAILED=1
        break
    fi

    echo ""
done

if [ "$FAILED" -eq 0 ]; then
    echo "========================================"
    echo "  All steps completed successfully (${BACKEND}${ACTION:+ $ACTION})"
    echo "========================================"
else
    echo "========================================"
    echo "  Build FAILED at ${LABEL}"
    echo "========================================"
    exit 1
fi
