SUMMARY = "eProsima Fast DDS-Gen, the IDL to C++ code generator for Fast DDS"
HOMEPAGE = "https://github.com/eProsima/Fast-DDS-Gen"
LICENSE = "Apache-2.0 & BSD-3-Clause & MPL-2.0"
LIC_FILES_CHKSUM = "file://LICENSE;md5=3b83ef96387f14655fc854ddc3c6bd57"

# Same release as scripts/install_fast_dds_gen.sh (FAST_DDS_GEN_TAG). The
# idl-parser submodule's Gradle build pulls ANTLR 4.13.2 and Rhino 1.7.14
# from Maven Central; fetch the same artifacts here.
SRC_URI = " \
    gitsm://github.com/eProsima/Fast-DDS-Gen.git;protocol=https;nobranch=1;tag=v${PV} \
    https://repo1.maven.org/maven2/org/antlr/antlr4/4.13.2/antlr4-4.13.2-complete.jar;name=antlr;unpack=0;downloadfilename=antlr4-complete.jar;subdir=jars \
    https://repo1.maven.org/maven2/org/mozilla/rhino/1.7.14/rhino-1.7.14.jar;name=rhino;unpack=0;downloadfilename=rhino.jar;subdir=jars \
    https://repo1.maven.org/maven2/org/mozilla/rhino-engine/1.7.14/rhino-engine-1.7.14.jar;name=rhinoengine;unpack=0;downloadfilename=rhino-engine.jar;subdir=jars \
    file://fastddsgen-build.sh \
    file://fastddsgen \
"
SRCREV = "bcbdd03090965b79fa2b992b106cd76dd9df6073"
SRC_URI[antlr.sha256sum] = "eae2dfa119a64327444672aff63e9ec35a20180dc5b8090b7a6ab85125df4d76"
SRC_URI[rhino.sha256sum] = "c9290b0d801bf0dbbbc44338e0f769b7650a0c5d04e6bb1aeb85775c0211b003"
SRC_URI[rhinoengine.sha256sum] = "961ed9bb342419d6cbf9a2064508c359e9a25cd636182030584b1b742c3f9928"

inherit native

DEPENDS = "temurin-jdk-bin-native"

do_compile() {
    export JAVA_HOME="${STAGING_LIBDIR_NATIVE}/jvm/temurin-jdk"
    export PATH="${JAVA_HOME}/bin:${PATH}"
    sh ${UNPACKDIR}/fastddsgen-build.sh ${S} ${UNPACKDIR}/jars ${B}/out ${PV}
}

do_install() {
    install -D -m 0644 ${B}/out/fastddsgen.jar ${D}${datadir}/fastddsgen/java/fastddsgen.jar
    install -D -m 0755 ${UNPACKDIR}/fastddsgen ${D}${bindir}/fastddsgen
}
