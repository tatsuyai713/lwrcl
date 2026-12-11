#!/usr/bin/env bash
set -euo pipefail

if [ "$#" -lt 1 ]; then
    echo "Usage: $0 <PID> [interval_sec]" >&2
    exit 1
fi

PID="$1"
INTERVAL="${2:-5}"

if ! kill -0 "$PID" 2>/dev/null; then
    echo "Process $PID is not running." >&2
    exit 1
fi

echo -e "Timestamp\tMemory (KB)\tCPU (%)\tThread Count"

while kill -0 "$PID" 2>/dev/null; do
    TIMESTAMP="$(date +"%Y-%m-%d %H:%M:%S")"
    MEMORY="$(pmap "$PID" 2>/dev/null | tail -n 1 | awk '/total/ {gsub(/K/, "", $2); print $2}' || echo "N/A")"
    CPU="$(ps -p "$PID" -o %cpu= 2>/dev/null | xargs || echo "N/A")"
    THREAD_COUNT="$(ls "/proc/${PID}/task" 2>/dev/null | wc -l || echo "N/A")"
    echo -e "${TIMESTAMP}\t${MEMORY}\t${CPU}\t${THREAD_COUNT}"
    sleep "$INTERVAL"
done
