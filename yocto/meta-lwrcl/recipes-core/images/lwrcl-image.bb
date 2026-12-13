SUMMARY = "Minimal image with lwrcl and its middleware"
DESCRIPTION = "A small root file system with the lwrcl CycloneDDS (with \
iceoryx), FastDDS, Native IPC and Zenoh backends. Besides the usual disk images it is \
written as a tar.zst archive, which docker/podman can import as a container \
image of the target architecture."
LICENSE = "MIT"

inherit core-image

IMAGE_INSTALL = " \
    packagegroup-core-boot \
    lwrcl-cyclonedds \
    lwrcl-fastdds \
    lwrcl-zenoh \
    lwrcl-native-ipc \
    iceoryx-roudi \
"
IMAGE_LINGUAS = ""

IMAGE_FSTYPES:append = " tar.zst"

# "bitbake lwrcl-image -c populate_sdk" makes an SDK installer for building
# lwrcl applications on the build host: the cross tool chain and a sysroot
# with the lwrcl headers and libraries of every backend.
TOOLCHAIN_HOST_TASK:append = " nativesdk-cmake nativesdk-ninja"
TOOLCHAIN_TARGET_TASK:append = " lwrcl-native-ipc-staticdev zenoh-cpp-dev lwrcl-cdr-dev lwrcl-cdr-staticdev"
