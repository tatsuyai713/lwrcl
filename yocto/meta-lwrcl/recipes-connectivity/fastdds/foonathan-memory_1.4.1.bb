SUMMARY = "foonathan/memory, the STL-compatible allocator library used by Fast DDS"
HOMEPAGE = "https://github.com/eProsima/memory"
LICENSE = "Zlib"
LIC_FILES_CHKSUM = "file://LICENSE;md5=858ac481b3e933be38e4d36cb0dfcee8"

# foonathan_memory_vendor v1.4.1 (scripts/install_fast_dds.sh,
# FOONATHAN_MEMORY_TAG) builds eProsima/memory at tag vendor-1.4.1. Build
# that tag directly: the vendor project would clone it at build time.
SRC_URI = "git://github.com/eProsima/memory.git;protocol=https;nobranch=1;tag=vendor-${PV}"
SRCREV = "1de8562aa2b8241ca3d562ddc6d1e9a5cfc07e94"

inherit cmake

EXTRA_OECMAKE = " \
    -DBUILD_SHARED_LIBS=ON \
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
    -DFOONATHAN_MEMORY_BUILD_EXAMPLES=OFF \
    -DFOONATHAN_MEMORY_BUILD_TESTS=OFF \
    -DFOONATHAN_MEMORY_BUILD_TOOLS=OFF \
"

FILES:${PN}-dev += "${libdir}/foonathan_memory/cmake ${datadir}/foonathan_memory"

BBCLASSEXTEND = "native nativesdk"

# The library is named libfoonathan_memory-<version>.so with no soname
# symlink, so it is the runtime library, not a -dev link.
FILES_SOLIBSDEV = ""
FILES:${PN} += "${libdir}/libfoonathan_memory-*.so"
INSANE_SKIP:${PN} += "dev-so"
