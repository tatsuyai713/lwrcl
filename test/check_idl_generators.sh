#!/usr/bin/env bash
# Exercise build_data_types.sh without configuring or installing the full IDL tree.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
tmp="$(mktemp -d "${TMPDIR:-/tmp}/lwrcl-gen-test.XXXXXXXX")"
trap 'rm -rf "$tmp"' EXIT
cp "$root/build_data_types.sh" "$tmp/"
cd "$tmp"
mkdir -p bin data_types 'custom sdk/bin' prefix/lib/cmake/{CycloneDDS,CycloneDDS-CXX}
touch prefix/lib/liblwrcl_cdr.a prefix/lib/cmake/CycloneDDS/CycloneDDSConfig.cmake \
    prefix/lib/cmake/CycloneDDS-CXX/CycloneDDS-CXXConfig.cmake
export PATH="$PWD/bin:$PATH" LWRCL_PREFIX="$PWD/prefix" IDLC_PREFIX='custom sdk'
export TMPDIR="$PWD"
cat >bin/cmake <<'SH'
#!/usr/bin/env bash
set -eu
if [ "$1" = --build ]; then exit 0; fi
if [ "${MODE}" = fastdds ]; then
    cd data_types
    fastddsgen 'test file.idl'
else
    printf '%s\n' "$@" >args
fi
SH
chmod +x bin/cmake
cat >'custom sdk/bin/idlc' <<'SH'
#!/usr/bin/env bash
set -eu
[ "$1" = -l ] && [ "$2" = cxx ] || exit 2
if [ "${MODE}" = working ]; then echo generated > Probe.hpp; fi
SH
chmod +x 'custom sdk/bin/idlc'
if MODE=missing bash build_data_types.sh native >diagnostic 2>&1; then exit 1; fi
grep -q 'libcycloneddsidlcxx' diagnostic
test ! -f args
MODE=working bash build_data_types.sh native
grep -Fxq -- "-DIDLC_REAL_EXECUTABLE=$PWD/custom sdk/bin/idlc" args
if compgen -G 'lwrcl-idlc.*' >/dev/null; then exit 1; fi
cat >'custom sdk/bin/gen tool' <<'SH'
#!/usr/bin/env bash
set -eu
test "$1" = 'test file.idl'
touch ../invoked
SH
chmod +x 'custom sdk/bin/gen tool'
MODE=fastdds FASTDDS_GEN_BIN='custom sdk/bin/gen tool' bash build_data_types.sh fastdds
test -f invoked
