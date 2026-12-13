SUMMARY = "Eclipse iceoryx zero-copy shared memory IPC"
DESCRIPTION = "Eclipse iceoryx, the shared memory transport behind the \
Cyclone DDS PSMX plug-in (psmx_iox). The iceoryx-roudi package holds the \
RouDi daemon that must run for zero-copy transport."
HOMEPAGE = "https://iceoryx.io"
LICENSE = "Apache-2.0"
LIC_FILES_CHKSUM = "file://LICENSE;md5=46d6aa0ba1fa2ed247cd8d42f20b72f4"

# Same release as scripts/install_iceoryx.sh (ICEORYX_TAG).
SRC_URI = " \
    git://github.com/eclipse-iceoryx/iceoryx.git;protocol=https;nobranch=1;tag=v${PV} \
    file://0001-allow-shm-without-acl.patch \
    file://iox-roudi.service \
    file://iox-roudi.init \
"
SRCREV = "35311bfe5338392d65b18f148de70b803f6fc48e"

OECMAKE_SOURCEPATH = "${S}/iceoryx_meta"

inherit cmake systemd update-rc.d

DEPENDS = "acl cpptoml"

# Same options as scripts/install_iceoryx.sh; cpptoml comes from its own
# recipe because the build may not download anything.
EXTRA_OECMAKE = " \
    -DBUILD_SHARED_LIBS=ON \
    -DBUILD_TEST=OFF \
    -DINTROSPECTION=OFF \
    -DBUILD_DOC=OFF \
    -DEXAMPLES=OFF \
    -DTOML_CONFIG=ON \
    -DDOWNLOAD_TOML_LIB=OFF \
"

do_install:append() {
    # The RouDi configuration example goes with the documentation.
    install -d ${D}${docdir}/${BPN}
    mv ${D}${prefix}/etc/roudi_config_example.toml ${D}${docdir}/${BPN}/
    rmdir ${D}${prefix}/etc

    install -d ${D}${systemd_system_unitdir} ${D}${sysconfdir}/init.d
    sed 's,@BINDIR@,${bindir},' ${UNPACKDIR}/iox-roudi.service \
        > ${D}${systemd_system_unitdir}/iox-roudi.service
    sed 's,@BINDIR@,${bindir},' ${UNPACKDIR}/iox-roudi.init \
        > ${D}${sysconfdir}/init.d/iox-roudi
    chmod 0755 ${D}${sysconfdir}/init.d/iox-roudi
    if ! ${@bb.utils.contains('DISTRO_FEATURES', 'systemd', 'true', 'false', d)}; then
        rm -rf ${D}${systemd_system_unitdir}
    fi
    if ! ${@bb.utils.contains('DISTRO_FEATURES', 'sysvinit', 'true', 'false', d)}; then
        rm -rf ${D}${sysconfdir}/init.d
    fi
}

# iceoryx_poshTargets.cmake checks that iox-roudi exists, so the sysroot
# needs it for find_package(iceoryx_posh) in Cyclone DDS.
SYSROOT_DIRS += "${bindir}"

PACKAGES =+ "${PN}-roudi"
FILES:${PN}-roudi = " \
    ${bindir}/iox-roudi \
    ${systemd_system_unitdir}/iox-roudi.service \
    ${sysconfdir}/init.d/iox-roudi \
"
FILES:${PN}-dev += "${libdir}/cmake"

SYSTEMD_PACKAGES = "${PN}-roudi"
SYSTEMD_SERVICE:${PN}-roudi = "iox-roudi.service"
INITSCRIPT_PACKAGES = "${PN}-roudi"
INITSCRIPT_NAME:${PN}-roudi = "iox-roudi"
INITSCRIPT_PARAMS:${PN}-roudi = "defaults 40"

BBCLASSEXTEND = "native nativesdk"

# The libraries have no soname version (libiceoryx_posh.so and so on), so
# the .so files are the runtime libraries, not -dev links.
FILES_SOLIBSDEV = ""
FILES:${PN} += "${libdir}/libiceoryx_*.so"
INSANE_SKIP:${PN} += "dev-so"
