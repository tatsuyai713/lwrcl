SUMMARY = "eProsima Fast CDR serialization library"
HOMEPAGE = "https://github.com/eProsima/Fast-CDR"
LICENSE = "Apache-2.0"
LIC_FILES_CHKSUM = "file://LICENSE;md5=3b83ef96387f14655fc854ddc3c6bd57"

# Same release as scripts/install_fast_dds.sh (FAST_CDR_TAG).
SRC_URI = "git://github.com/eProsima/Fast-CDR.git;protocol=https;nobranch=1;tag=v${PV}"
SRCREV = "d5906d720193175e898df569c8531b095648e668"

inherit cmake

EXTRA_OECMAKE = " \
    -DBUILD_SHARED_LIBS=ON \
    -DCMAKE_CXX_STANDARD=17 \
    -DBUILD_TESTING=OFF \
"

FILES:${PN}-dev += "${libdir}/cmake"

BBCLASSEXTEND = "native nativesdk"
