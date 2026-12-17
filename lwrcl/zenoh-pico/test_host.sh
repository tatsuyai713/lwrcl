#!/usr/bin/env bash
# Run in a ROS 2 shell with rmw_zenohd already listening on localhost.
set -euo pipefail
app=$(cd "$(dirname "$0")" && pwd)
dir="$app/build"
export TMPDIR="$dir/scratch" TMP="$dir/scratch" TEMP="$dir/scratch"
export PYTHONDONTWRITEBYTECODE=1 RMW_IMPLEMENTATION=rmw_zenoh_cpp
cyclone=${CYCLONE_PREFIX:-"$dir/host"}
cdr=${CYCLONE_CXX:-"$dir/cyclonedds-cxx"}
pico=${PICO:-"$dir/zenoh-pico"}
if [[ ! -x "$cyclone/bin/idlc" || ! -d "$pico" ]]; then
    echo "Run lwrcl-zephyr setup first" >&2
    exit 1
fi
# The Linux build writes config.h in its source tree.
if [[ ! -d "$dir/pico-linux" ]]; then
    git clone --quiet --no-hardlinks "$pico" "$dir/pico-linux"
fi
cmake -S "$dir/pico-linux" -B "$dir/pico-lib" -DBUILD_EXAMPLES=OFF -DBUILD_TESTING=OFF
cmake --build "$dir/pico-lib" -j "${JOBS:-4}"

check_node() {
    local source_file=$1 type=$2
    shift 2
    LD_LIBRARY_PATH="$cyclone/lib:${LD_LIBRARY_PATH:-}" cmake -S "$app" -B "$dir/host-test" \
        -DHOST_ONCE=ON -DAPP_SOURCE="$source_file" -DPICO="$dir/pico-linux" \
        -DPICO_LIB="$dir/pico-lib/lib/libzenohpico.so" -DCYCLONE_CXX="$cdr" \
        -DIDLC="$cyclone/bin/idlc" -DROUTER=tcp/127.0.0.1:7447 \
        -DDOMAIN="${ROS_DOMAIN_ID:-0}" -DTYPE="$type" -DROS_SHARE="${ROS_SHARE:-}"
    cmake --build "$dir/host-test" -j "${JOBS:-4}"
    python3 "$app/$1" "$dir/host-test/app" "${@:2}"
    echo "Passed: ${source_file##*/} $type"
}
check_node "$app/main.cpp" std_msgs/msg/String test_ros.py
check_node "$app/main.cpp" geometry_msgs/msg/Twist test_ros.py --twist
check_node "$app/main.cpp" std_msgs/msg/UInt8MultiArray test_ros.py --array
check_node "$app/../../apps/lwrcl_example/src/example_class_pubsub_executor.cpp" \
    std_msgs/msg/String test_examples.py
