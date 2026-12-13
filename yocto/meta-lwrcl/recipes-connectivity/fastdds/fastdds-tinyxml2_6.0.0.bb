SUMMARY = "TinyXML-2 at the revision Fast DDS pins"
DESCRIPTION = "TinyXML-2 6.0.0, the thirdparty/tinyxml2 submodule of Fast DDS \
v3.6.3, built as its own library as scripts/install_fast_dds.sh does."
HOMEPAGE = "https://github.com/leethomason/tinyxml2"
LICENSE = "Zlib"
LIC_FILES_CHKSUM = "file://tinyxml2.h;beginline=1;endline=22;md5=c19221dbd8a66ad3090462af4c5de5e7"

SRC_URI = " \
    git://github.com/leethomason/tinyxml2.git;protocol=https;nobranch=1;tag=${PV} \
    file://0001-tinyxml2-drop-CMP0063-OLD.patch \
"
SRCREV = "8c8293ba8969a46947606a93ff0cb5a083aab47a"

inherit cmake

EXTRA_OECMAKE = " \
    -DBUILD_SHARED_LIBS=ON \
    -DBUILD_STATIC_LIBS=OFF \
    -DBUILD_TESTS=OFF \
    -DBUILD_TESTING=OFF \
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
    -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
"

FILES:${PN}-dev += "${libdir}/cmake"

# meta-oe's libtinyxml2 installs the same headers and CMake package.
RCONFLICTS:${PN}-dev = "libtinyxml2-dev"

BBCLASSEXTEND = "native nativesdk"
