SUMMARY = "zenoh-cpp, the C++ API of the Eclipse zenoh protocol (header only)"
HOMEPAGE = "https://github.com/eclipse-zenoh/zenoh-cpp"
LICENSE = "Apache-2.0 | EPL-2.0"
LIC_FILES_CHKSUM = "file://LICENSE;md5=530d837aca648e45704db71dedff39c4"

require zenoh.inc

# The commit scripts/install_zenoh.sh builds (ZENOH_CPP_COMMIT).
SRC_URI = "git://github.com/eclipse-zenoh/zenoh-cpp.git;protocol=https;nobranch=1"
SRCREV = "1e343e61b92a73af3bc247c178214bcc1042c34c"
PV .= "+git"

inherit cmake

EXTRA_OECMAKE = " \
    -DCMAKE_INSTALL_PREFIX=${ZENOH_PREFIX} \
    -DZENOHCXX_ZENOHC=OFF \
    -DZENOHCXX_ENABLE_TESTS=OFF \
    -DZENOHCXX_ENABLE_EXAMPLES=OFF \
"

# Headers and a CMake package only.
ALLOW_EMPTY:${PN} = "1"
FILES:${PN}-dev = "${ZENOH_PREFIX}/include ${ZENOH_PREFIX}/lib/cmake ${ZENOH_PREFIX}/lib/pkgconfig"
RDEPENDS:${PN}-dev += "zenoh-c-dev"
SYSROOT_DIRS += "${ZENOH_PREFIX}"
