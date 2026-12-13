SUMMARY = "Standalone CDR serialization library for lwrcl's zenoh backend"
DESCRIPTION = "The CDR streaming code of Cyclone DDS C++, built without the \
DDS runtime by lwrcl's scripts/install_lwrcl_cdr.sh, with CycloneDDS and \
CycloneDDS-CXX stub CMake packages so that idlc-generated message types \
build against it."
HOMEPAGE = "https://github.com/tatsuyai713/lwrcl"
LICENSE = "EPL-2.0 | BSD-3-Clause"
LIC_FILES_CHKSUM = "file://LICENSE;md5=ca2dafd1f07f3cd353d0454d3c4d9e80"

require zenoh.inc

# The CDR code of the same Cyclone DDS C++ release as cyclonedds-cxx, and the
# lwrcl script that builds it (from the lwrcl checkout, see conf/layer.conf).
FILESEXTRAPATHS:prepend := "${LWRCL_SRC_DIR}/scripts:"
SRC_URI = " \
    git://github.com/eclipse-cyclonedds/cyclonedds-cxx.git;protocol=https;nobranch=1;tag=${PV} \
    file://install_lwrcl_cdr.sh \
"
SRCREV = "76be2c8634087f4894c67470e523c41167f506eb"

inherit cmake

do_configure[noexec] = "1"

do_compile() {
    # Build into a stage under WORKDIR; the script writes the CMake
    # packages with paths relative to their own location.
    rm -rf ${B}/stage ${B}/work
    TMPDIR=${B} bash ${UNPACKDIR}/install_lwrcl_cdr.sh \
        --prefix ${B}/stage \
        --src ${S} \
        --build-dir ${B}/work \
        --jobs ${@oe.utils.parallel_make(d)} \
        -- ${OECMAKE_GENERATOR_ARGS} -DCMAKE_TOOLCHAIN_FILE:FILEPATH=${WORKDIR}/toolchain.cmake
}

do_install() {
    install -d ${D}${ZENOH_PREFIX}
    cp -R --no-preserve=ownership ${B}/stage/. ${D}${ZENOH_PREFIX}/
}

# A static library, headers and CMake packages: everything is -dev.
ALLOW_EMPTY:${PN} = "1"
FILES:${PN}-dev = "${ZENOH_PREFIX}/include ${ZENOH_PREFIX}/lib/cmake"
FILES:${PN}-staticdev = "${ZENOH_PREFIX}/lib/liblwrcl_cdr.a"
SYSROOT_DIRS += "${ZENOH_PREFIX}"
