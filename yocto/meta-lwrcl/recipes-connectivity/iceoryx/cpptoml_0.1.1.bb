SUMMARY = "Header-only TOML parser for C++"
DESCRIPTION = "cpptoml, used by the iceoryx RouDi daemon for its TOML \
configuration. iceoryx would otherwise download it while configuring."
HOMEPAGE = "https://github.com/skystrife/cpptoml"
LICENSE = "MIT"
LIC_FILES_CHKSUM = "file://LICENSE;md5=8739ce451f437fa9493b37a405fb16f1"

# The release iceoryx 2.0.8 pins in iceoryx_posh/cmake/cpptoml.
SRC_URI = "git://github.com/skystrife/cpptoml.git;protocol=https;nobranch=1;tag=v${PV}"
SRCREV = "fededad7169e538ca47e11a9ee9251bc361a9a65"

inherit cmake

EXTRA_OECMAKE = " \
    -DENABLE_LIBCXX=OFF \
    -DCPPTOML_BUILD_EXAMPLES=OFF \
    -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
"

# Header only: everything belongs to the -dev package.
ALLOW_EMPTY:${PN} = "1"
FILES:${PN}-dev += "${prefix}/lib/cmake"

BBCLASSEXTEND = "native nativesdk"
