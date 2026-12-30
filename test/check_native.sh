#!/usr/bin/env bash
# Validate the actual runtime closure and socket families in a clean environment.
set -euo pipefail
prefix=${1:-/opt/native-libs}
root=$(cd "$(dirname "$0")/.." && pwd)
export BIN_DIR=${BIN_DIR:-$root/benchmarks/latency/bin}
export NATIVE_LD="$prefix/lib" LD_LIBRARY_PATH="$prefix/lib" BENCH_CPUS=""
scratch=$(mktemp -d)
trap 'rm -rf "$scratch"' EXIT

for binary in "$prefix/lib/liblwrcl_native.so" "$BIN_DIR"/delivery_native_{normal,fixed,fixed_loan}; do
    deps=$(ldd "$binary")
    if grep -Eq 'not found|lib(ddsc|fastdds|fastrtps|ndds|zenoh|vsomeip|lwrcl\.)' <<< "$deps"; then
        echo "Unexpected dependency in $binary" >&2
        echo "$deps" >&2
        exit 1
    fi
done

# Also detect code which tries to open network sockets when no DDS is installed.
export CYCLONEDDS_URI=file:///invalid-native-must-ignore-this
strace -f -e trace=socket -o "$scratch/sockets" \
    "$root/benchmarks/latency/profile_native.py" --smoke --modes native --output "$scratch/audit.csv"
grep -q 'socket(AF_UNIX,' "$scratch/sockets"
if grep -E 'socket\(AF_INET6?,' "$scratch/sockets"; then
    echo "Native opened a network socket" >&2
    exit 1
fi
# Tracing adds context switches to every syscall, including the benchmark
# clock and wakeups. Report delivery metrics only from runs without strace.
"$root/benchmarks/latency/profile_native.py" --smoke --modes native --output "$scratch/check.csv"
cat "$scratch/check.csv"
"$root/benchmarks/latency/profile_native.py" --smoke --fixed-ipc --native-only --output "$scratch/fixed.csv"
cat "$scratch/fixed.csv"
