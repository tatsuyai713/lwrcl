SUMMARY = "Eclipse Temurin OpenJDK 21 (prebuilt) for build-time Java tools"
DESCRIPTION = "A prebuilt JDK for the build host, used to compile and run \
fastddsgen. Nothing from it goes into the target image."
HOMEPAGE = "https://adoptium.net"
LICENSE = "GPL-2.0-with-classpath-exception"
LIC_FILES_CHKSUM = "file://legal/java.base/LICENSE;md5=3e0b59f8fac05c3c03d4a26bbda13f8f"

inherit native

JDK_BUILD = "2"
JDK_ARCH = "${@ {'x86_64': 'x64', 'aarch64': 'aarch64'}.get(d.getVar('BUILD_ARCH'), 'unsupported')}"
SRC_URI = "https://github.com/adoptium/temurin21-binaries/releases/download/jdk-${PV}%2B${JDK_BUILD}/OpenJDK21U-jdk_${JDK_ARCH}_linux_hotspot_${PV}_${JDK_BUILD}.tar.gz;name=${JDK_ARCH};subdir=${BP};striplevel=1"
SRC_URI[x64.sha256sum] = "bb8a93f9ae6e7a693b2b721e85dbeff26ae1a77447985a8d7afcdd9c7cf6222e"
SRC_URI[aarch64.sha256sum] = "8c72816a6b308842d5ed1f13e5826b69c567da4784f7238d7e800efa71fe54b1"

python () {
    if d.getVar('JDK_ARCH') == 'unsupported':
        raise bb.parse.SkipRecipe('No Temurin JDK for build architecture %s' % d.getVar('BUILD_ARCH'))
}

do_configure[noexec] = "1"
do_compile[noexec] = "1"

do_install() {
    install -d ${D}${libdir}/jvm/temurin-jdk
    cp -R --no-preserve=ownership ${S}/. ${D}${libdir}/jvm/temurin-jdk/
}

# Prebuilt binaries: leave them as Adoptium ships them.
INHIBIT_SYSROOT_STRIP = "1"
INSANE_SKIP:${PN} += "already-stripped"
