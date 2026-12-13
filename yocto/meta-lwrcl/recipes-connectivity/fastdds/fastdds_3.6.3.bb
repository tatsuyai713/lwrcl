SUMMARY = "eProsima Fast DDS"
DESCRIPTION = "eProsima Fast DDS (formerly Fast RTPS), a C++ implementation \
of the OMG DDS standard."
HOMEPAGE = "https://github.com/eProsima/Fast-DDS"
LICENSE = "Apache-2.0"
LIC_FILES_CHKSUM = "file://LICENSE;md5=3b83ef96387f14655fc854ddc3c6bd57"

# Same release as scripts/install_fast_dds.sh (FAST_DDS_TAG). The submodules
# carry the Asio headers Fast DDS is built with (THIRDPARTY_Asio=FORCE).
SRC_URI = "gitsm://github.com/eProsima/Fast-DDS.git;protocol=https;nobranch=1;tag=v${PV}"
SRCREV = "16c31a885b99c966431cf66c6acba14e955141aa"

inherit cmake

DEPENDS = "fastcdr foonathan-memory fastdds-tinyxml2 openssl"

# The same choices as scripts/install_fast_dds.sh.
EXTRA_OECMAKE = " \
    -DBUILD_SHARED_LIBS=ON \
    -DCMAKE_CXX_STANDARD=17 \
    -DTHIRDPARTY_Asio=FORCE \
    -DTHIRDPARTY_TinyXML2=OFF \
    -DTHIRDPARTY_fastcdr=OFF \
    -DTHIRDPARTY_UPDATE=OFF \
    -DCOMPILE_EXAMPLES=OFF \
    -DBUILD_TESTING=OFF \
    -DCMAKE_CXX_FLAGS='${CXXFLAGS} -DASIO_HAS_PTHREADS=1' \
"

FILES:${PN} += "${datadir}/fastdds/LICENSE"

# The fastdds command line tool (discovery server, shm clean, XML check) is
# a Python script under ${prefix}/tools.
PACKAGES =+ "${PN}-tools"
FILES:${PN}-tools = "${bindir}/fastdds ${bindir}/ros-discovery ${prefix}/tools"
RDEPENDS:${PN}-tools = "python3-core python3-xml"
FILES:${PN}-dev += "${datadir}/fastdds/cmake ${libdir}/cmake"

BBCLASSEXTEND = "native nativesdk"
