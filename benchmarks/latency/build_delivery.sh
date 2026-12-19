#!/usr/bin/env bash
# Build one backend per invocation. Native never links a middleware runtime.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
out=${BIN_DIR:-$here/bin}
mkdir -p "$out"
backend=${1:-cyclonedds}
runtime=-llwrcl
prefix=
case "$backend" in
  native)
    dds=${LWRCL_PREFIX:-/opt/native-libs}
    runtime=-llwrcl_native
    extra=(-DLWRCL_NATIVE_IPC=1 "$dds/lib/liblwrcl_cdr.a") ;;
  cyclonedds)
    dds=${DDS_PREFIX:-/opt/cyclonedds}
    ice=${ICEORYX_PREFIX:-/opt/iceoryx}
    extra=("-I$dds/include/ddscxx" "-L$ice/lib" -lddscxx -lddsc)
    for dir in "$ice"/include/iceoryx/v*; do extra+=("-I$dir"); done ;;
  fastdds)
    dds=${DDS_PREFIX:-/opt/fast-dds}
    extra=(-lfastdds -lfastcdr) ;;
  autosar)
    dds=${DDS_PREFIX:-/opt/cyclonedds}
    ice=${ICEORYX_PREFIX:-/opt/iceoryx}
    ap=${AUTOSAR_AP_PREFIX:-/opt/autosar-ap}
    vs=${VSOMEIP_PREFIX:-/opt/vsomeip}
    prefix=${LWRCL_PREFIX:-$ap-libs}
    extra=(-DARA_COM_USE_CYCLONEDDS=1 -DARA_COM_USE_ICEORYX=1 -DARA_COM_USE_VSOMEIP=1
           "-I$prefix/share/lwrcl/autosar/generated" "-I$dds/include/ddscxx"
           "-I$ap/include" "-I$vs/include" "-L$ap/lib" "-L$vs/lib" "-L$ice/lib"
           -lara_com -lara_crypto -lara_core -lcrypto -lasync_bsd_socket_lib -lvsomeip3
           -liceoryx_posh -liceoryx_hoofs -liceoryx_platform -lddscxx -lddsc -lrt)
    for dir in "$ice"/include/iceoryx/v*; do extra+=("-I$dir"); done ;;
  zenoh)
    dds=${DDS_PREFIX:-/opt/zenoh}
    extra=(-DZENOHCXX_ZENOHC -lzenohc -llwrcl_cdr) ;;
  *) echo "Expected native, cyclonedds, fastdds, zenoh or autosar" >&2; exit 2 ;;
esac
prefix=${prefix:-${LWRCL_PREFIX:-$dds-libs}}
if [[ $backend == native ]]; then prefix=$dds; fi
modes=(normal)
messages=(-lstd_msgs -lsensor_msgs)
if [[ ${2:-} == --fixed-ipc && $backend =~ ^(cyclonedds|native)$ ]]; then
    modes=(fixed)
    if [[ $backend == native ]]; then modes+=(fixed_loan); fi
    messages=(-lfixedsized_msgs -lstd_msgs)
elif [[ $# -gt 1 ]]; then
    echo "Only cyclonedds and native support --fixed-ipc" >&2
    exit 2
fi
for mode in "${modes[@]}"; do
    flags=()
    if [[ $mode == fixed* ]]; then flags+=(-DBENCH_FIXED); fi
    if [[ $mode == fixed_loan ]]; then flags+=(-DBENCH_LOAN); fi
    name="delivery_${backend}_${mode}"
    echo "Building $name"
    "${CXX:-g++}" -O2 -DNDEBUG -std=c++17 -pthread "${flags[@]}" \
        -I"$prefix/include" -I"$dds/include" "$here/src/delivery.cpp" \
        -L"$prefix/lib" -L"$dds/lib" -Wl,-rpath-link,"$prefix/lib:$dds/lib${ice:+:$ice/lib}" "$runtime" "${messages[@]}" -lbuiltin_interfaces -lrcl_interfaces \
        "${extra[@]}" -lyaml-cpp -o "$out/$name"
done
