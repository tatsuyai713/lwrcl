SUMMARY = "Eclipse Cyclone DDS C++ binding"
DESCRIPTION = "The C++17 API for Eclipse Cyclone DDS. The native variant \
provides the idlc C++ back-end (libcycloneddsidlcxx)."
HOMEPAGE = "https://cyclonedds.io"
LICENSE = "EPL-2.0 | BSD-3-Clause"
LIC_FILES_CHKSUM = "file://LICENSE;md5=ca2dafd1f07f3cd353d0454d3c4d9e80"

# Same release as scripts/install_cyclonedds.sh (CYCLONEDDS_CXX_TAG).
SRC_URI = "git://github.com/eclipse-cyclonedds/cyclonedds-cxx.git;protocol=https;nobranch=1;tag=${PV}"
SRCREV = "76be2c8634087f4894c67470e523c41167f506eb"

inherit cmake

DEPENDS = "cyclonedds"
DEPENDS:append:class-target = " cyclonedds-native cyclonedds-cxx-native"

EXTRA_OECMAKE = " \
    -DBUILD_SHARED_LIBS=ON \
    -DCMAKE_CXX_STANDARD=17 \
    -DBUILD_TESTING=OFF \
    -DBUILD_EXAMPLES=OFF \
"
# The target build generates code with the native idlc and C++ back-end.
EXTRA_OECMAKE:append:class-target = " \
    -DBUILD_IDLLIB=OFF \
    -D_idlcxx_shared_lib=${STAGING_LIBDIR_NATIVE}/libcycloneddsidlcxx.so \
"

FILES:${PN}-dev += "${libdir}/cmake"

BBCLASSEXTEND = "native nativesdk"
