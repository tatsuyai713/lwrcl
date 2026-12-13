# lwrcl on Yocto (meta-lwrcl)

[日本語](README_JA.md)

`meta-lwrcl` is a Yocto layer that builds lwrcl and the middleware it runs on. It covers four backends:

| Recipe | Backend | Installed to |
|---|---|---|
| `lwrcl-cyclonedds` | Cyclone DDS 11.1.0 + iceoryx 2.0.8 (shared-memory zero copy) | `/opt/cyclonedds-libs` |
| `lwrcl-fastdds` | Fast DDS 3.6.3 | `/opt/fast-dds-libs` |
| `lwrcl-zenoh` | zenoh-c / zenoh-cpp 1.10.1 | `/opt/zenoh-libs` (zenoh in `/opt/zenoh`) |
| `lwrcl-native-ipc` | Native IPC (UDS and shared memory) | `/opt/native-libs` |

The middleware versions are the ones lwrcl's install scripts (`scripts/install_*.sh`) use, so a Yocto image runs the same stack as the Linux, macOS and QNX builds.

## Supported Yocto release

The layer targets **Yocto 6.0 (wrynose)**: `LAYERSERIES_COMPAT = "wrynose"`. It needs only openembedded-core (`LAYERDEPENDS = "core"`); meta-openembedded is not required.

It is built and tested on the same openembedded-core and bitbake commits that [pollen-robotics/microduck_yocto](https://github.com/pollen-robotics/microduck_yocto) pins:

| Repository | Branch | Commit |
|---|---|---|
| openembedded-core | wrynose | `ae5a301091f5b0574ea7444aab40b309b6d9f3f2` |
| bitbake | 2.18 | `6e260eb6ab1631607ea414d9ff8ede1155faa5d9` |

poky has no wrynose branch, so openembedded-core and bitbake are checked out separately.

## Quick start with kas

```bash
pip install kas
kas build yocto/kas/lwrcl-qemuarm64.yml
```

This builds the four lwrcl recipes for `qemuarm64` with `nodistro`.

## Adding the layer to an existing build

```bash
bitbake-layers add-layer /path/to/lwrcl/yocto/meta-lwrcl
```

Then add the packages to an image, for example in `local.conf`:

```
IMAGE_INSTALL:append = " lwrcl-cyclonedds iceoryx-roudi"
```

The lwrcl recipes build the lwrcl checkout the layer lives in (`yocto/meta-lwrcl` → the repository root) with `externalsrc`. To build another checkout, set `LWRCL_SRC_DIR`.

## Recipes

| Recipe | What it builds |
|---|---|
| `lwrcl-cyclonedds`, `lwrcl-fastdds`, `lwrcl-zenoh` | `libraries/` (yaml-cpp, tf2 and so on), `data_types/` (ROS message types) and `lwrcl/`, the same three steps as `build_all.sh` |
| `lwrcl-native-ipc` | yaml-cpp, IDL-generated types, standalone CDR and `liblwrcl_native.so`. Link with `-llwrcl_native` and the message libraries from the Native prefix. |
| `cyclonedds`, `cyclonedds-cxx` | Cyclone DDS C and C++. The target build has the iceoryx PSMX plug-in (`psmx_iox`). The native build provides `idlc` and the C++ generator. |
| `iceoryx`, `cpptoml` | iceoryx 2.0.8. The `iceoryx-roudi` package holds `iox-roudi` with a systemd unit and a SysV init script. |
| `fastdds`, `fastcdr`, `foonathan-memory`, `fastdds-tinyxml2` | Fast DDS 3.6.3 and the dependencies its install script uses |
| `fastddsgen-native`, `temurin-jdk-bin-native` | fastddsgen 4.3.1, built with `javac` (no Gradle), and the JDK that runs it on the build host |
| `zenoh-c`, `zenoh-cpp`, `lwrcl-cdr` | zenoh-c and zenoh-cpp 1.10.1 and the standalone CDR library that zenoh messages are serialized with |

The build does not download anything outside `do_fetch`: the zenoh-c crates are listed in `zenoh-c-crates.inc`, cpptoml has its own recipe, and the Fast DDS third-party sources come from git submodules.

## Cyclone DDS shared memory (iceoryx)

`lwrcl-cyclonedds` installs `/opt/cyclonedds-libs/etc/cyclonedds-lwrcl.xml`, which turns on the iceoryx PSMX. lwrcl uses it only while RouDi is running:

- `iox-roudi` running: publishers loan from shared memory, and fixed-size types such as `fixedsized_msgs` are zero copy.
- `iox-roudi` not running: lwrcl prints a message and starts Cyclone DDS without shared memory (network transport).

`iceoryx-roudi` starts `iox-roudi` at boot through systemd or SysV init, depending on `DISTRO_FEATURES`. `CYCLONEDDS_URI` overrides the configuration as usual.

- With its built-in configuration RouDi reserves about 216 MB in `/dev/shm`. A tmpfs is half of the RAM by default, so the target needs about 512 MB of RAM or a larger `/dev/shm` (`runqemu ... qemuparams="-m 1024"` for qemuarm64). Otherwise RouDi stops with `SIGBUS`. A smaller pool can be set in `/etc/iceoryx/roudi_config.toml` (see `roudi_config_example.toml` in the `iceoryx-doc` package).
- Topics with `TRANSIENT_LOCAL` durability (for example `/tf_static`) go over the network, because the iceoryx PSMX keeps no history for subscribers that join later.

## Prebuilt images on GHCR

The qemuarm64 build is published on the GitHub Container Registry, so you do not have to run the build yourself:

| Image | Contents |
|---|---|
| `ghcr.io/tatsuyai713/lwrcl-yocto` | Runtime root file system (linux/arm64) with the four backends and `iox-roudi` |
| `ghcr.io/tatsuyai713/lwrcl-yocto-sdk` | Ubuntu 24.04 (linux/amd64) with the SDK installed in `/opt/lwrcl-sdk` and its environment loaded (about 5 GB) |

Tags: `latest` and `wrynose-<commit>` for the commit the images were built from.

```bash
# Run the target image (on an x86_64 host this needs qemu-user binfmt, e.g. the qemu-user-static package)
docker run --rm -it --platform linux/arm64 --shm-size=512m ghcr.io/tatsuyai713/lwrcl-yocto

# Cross-compile in the SDK image (see the compile command below)
docker run --rm -it -v $PWD:/work ghcr.io/tatsuyai713/lwrcl-yocto-sdk
```

The images are built on a developer machine, not in CI: a Yocto build needs more disk space and time than the hosted runners give. After a new build, publish both from the build directory:

```bash
TAG=wrynose-$(git -C <lwrcl> rev-parse --short HEAD)
zstd -dc tmp/deploy/images/qemuarm64/lwrcl-image-qemuarm64.rootfs.tar.zst \
  | docker import --platform linux/arm64 --change 'CMD ["/bin/sh"]' - ghcr.io/tatsuyai713/lwrcl-yocto:$TAG
```

For the SDK image, copy the installer from `tmp/deploy/sdk/` to `sdk.sh` and build with [docker/Dockerfile.sdk](docker/Dockerfile.sdk):

```bash
mkdir ctx && cp tmp/deploy/sdk/oecore-*-toolchain-*.sh ctx/sdk.sh
docker build -f <lwrcl>/yocto/docker/Dockerfile.sdk -t ghcr.io/tatsuyai713/lwrcl-yocto-sdk:$TAG ctx
```

Tag both images `latest` as well and `docker push` them.

## Containers and development environments

`lwrcl-image` is a small image with the four backends and `iox-roudi`:

```bash
kas build yocto/kas/lwrcl-qemuarm64.yml    # or: bitbake lwrcl-image
```

Besides the disk image it writes the root file system as `tmp/deploy/images/<machine>/lwrcl-image-<machine>.rootfs.tar.zst`, which docker or podman can import as an image of the target architecture:

```bash
zstd -dc lwrcl-image-qemuarm64.rootfs.tar.zst | docker import --platform linux/arm64 - lwrcl:yocto
docker run --rm -it --platform linux/arm64 --shm-size=512m lwrcl:yocto /bin/sh
```

On an x86_64 host this needs qemu-user binfmt support (`qemu-user-static`). Nothing starts `iox-roudi` in a container: start it yourself before the applications if you use shared memory.

To build lwrcl applications on the host, make an SDK (cross compiler, CMake, Ninja and a sysroot with the lwrcl headers and libraries of every backend). The installer is about 450 MB and installs about 3.5 GB. The SDK environment sets `CXX`, `CMAKE_TOOLCHAIN_FILE` and the sysroot; for example, with the CycloneDDS backend:

```bash
bitbake lwrcl-image -c populate_sdk
./tmp/deploy/sdk/oecore-*-toolchain-*.sh -d /opt/lwrcl-sdk -y
source /opt/lwrcl-sdk/environment-setup-*
P=$OECORE_TARGET_SYSROOT/opt/cyclonedds-libs
$CXX -std=c++17 main.cpp -I$P/include -I$OECORE_TARGET_SYSROOT/usr/include/ddscxx \
    -L$P/lib -llwrcl -lstd_msgs -lbuiltin_interfaces -lddscxx -lddsc \
    -Wl,-rpath-link,$P/lib -Wl,-rpath,/opt/cyclonedds-libs/lib -o app
```

For a Native IPC application using String, use the same SDK environment and the Native prefix.

```bash
P=$OECORE_TARGET_SYSROOT/opt/native-libs
$CXX -std=c++17 -pthread main.cpp -I$P/include -L$P/lib \
    -llwrcl_native -lstd_msgs -lbuiltin_interfaces -lyaml-cpp -llwrcl_cdr \
    -Wl,-rpath-link,$P/lib -Wl,-rpath,/opt/native-libs/lib -o app
```

To reuse the build in another build directory or a CI container, share `DL_DIR` (sources, about 10 GB) and `SSTATE_DIR` (build results, about 7.5 GB including the SDK). `tmp/` (20–45 GB) is not needed: BitBake restores it from the shared state.

## Building an application

On the target, link against `/opt/<backend>-libs`, as on other Linux systems. lwrcl installs no CMake package files, so add the include and library directories yourself. In a recipe, depend on the lwrcl recipe and use the sysroot paths:

```
DEPENDS += "lwrcl-cyclonedds"
LWRCL = "${STAGING_DIR_HOST}/opt/cyclonedds-libs"
CXXFLAGS += "-I${LWRCL}/include -I${STAGING_INCDIR}/ddscxx"
LDFLAGS += "-L${LWRCL}/lib -Wl,-rpath-link,${LWRCL}/lib -Wl,-rpath,/opt/cyclonedds-libs/lib"
RDEPENDS:${PN} += "lwrcl-cyclonedds"
```

The libraries carry a RUNPATH to `/opt/<backend>-libs/lib`, so `LD_LIBRARY_PATH` is not needed on the target.
