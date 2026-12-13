SUMMARY = "Eclipse Cyclone DDS"
DESCRIPTION = "Eclipse Cyclone DDS, the C implementation of the OMG DDS \
standard. The native variant provides the idlc IDL compiler."
HOMEPAGE = "https://cyclonedds.io"
LICENSE = "EPL-2.0 | BSD-3-Clause"
LIC_FILES_CHKSUM = "file://LICENSE;md5=ca2dafd1f07f3cd353d0454d3c4d9e80"

# Same release as scripts/install_cyclonedds.sh (CYCLONEDDS_TAG).
SRC_URI = "git://github.com/eclipse-cyclonedds/cyclonedds.git;protocol=https;nobranch=1;tag=${PV}"
SRCREV = "179ae6fe82c9954c73aa5e31bd28f994a853dcf1"

inherit cmake

DEPENDS = "openssl"
DEPENDS:append:class-target = " iceoryx"
DEPENDS:append:class-target = " cyclonedds-native"

# The target build has the iceoryx PSMX plug-in (psmx_iox) for zero-copy
# transport, as scripts/install_cyclonedds.sh builds it; the native idlc
# build does not need it.
EXTRA_OECMAKE = " \
    -DBUILD_SHARED_LIBS=ON \
    -DENABLE_LTO=OFF \
    -DENABLE_SOURCE_SPECIFIC_MULTICAST=ON \
    -DBUILD_TESTING=OFF \
    -DBUILD_EXAMPLES=OFF \
"
# The target build uses idlc from cyclonedds-native.
EXTRA_OECMAKE:append:class-target = " \
    -DBUILD_IDLC=OFF \
    -DBUILD_DDSPERF=OFF \
    -DENABLE_ICEORYX=ON \
    -D_idlc_backend=${STAGING_LIBDIR_NATIVE}/libcycloneddsidlc.so \
"
EXTRA_OECMAKE:append:class-native = " -DBUILD_IDLC=ON -DBUILD_DDSPERF=OFF -DENABLE_ICEORYX=OFF"
EXTRA_OECMAKE:append:class-nativesdk = " -DENABLE_ICEORYX=OFF"

# psmx_iox is loaded with dlopen when a configuration names it.
RRECOMMENDS:${PN}:class-target = "iceoryx-roudi"

FILES:${PN}-dev += "${libdir}/cmake"

# Plug-ins are loaded with dlopen by their unversioned name (psmx_iox ->
# libpsmx_iox.so, the security plug-ins have no soname at all), so those
# .so files belong to the runtime package. Only the link libraries go to -dev.
FILES_SOLIBSDEV = "${libdir}/libddsc.so ${libdir}/libcycloneddsdyntypelib.so"
FILES:${PN} += "${libdir}/libdds_security_*.so ${libdir}/libpsmx_iox.so"
INSANE_SKIP:${PN} += "dev-so"

BBCLASSEXTEND = "native nativesdk"
