#!/usr/bin/env bash
# Called by lwrcl-zephyr setup with all paths resolved relative to the checkout.
set -euo pipefail
jobs=${JOBS:-4}
for tool in git python3 cmake curl tar xz sha256sum gcc g++ bison flex wget; do
    command -v "$tool" >/dev/null || { echo "Missing $tool. See $app/README.md" >&2; exit 1; }
done

clone_release() {
    local dest=$1 repo=$2 version=$3
    if [[ ! -d "$dest" ]]; then
        git clone --depth 1 --branch "$version" "https://github.com/$repo.git" "$dest"
    fi
}

fetch_sdk() (
    cd "$local_dir/downloads"
    local archive=$1
    if [[ ! -f "$archive" ]]; then
        curl --fail --location --retry 3 --output "$archive.part" \
            "https://github.com/zephyrproject-rtos/sdk-ng/releases/download/v0.17.2/$archive"
        mv "$archive.part" "$archive"
    fi
    grep -F "  $archive" "$app/sdk.sha256" | sha256sum --check -
    tar -xJf "$archive" -C "$2"
)

install_sdk() {
    local sdk=$ZEPHYR_SDK_INSTALL_DIR arch
    if [[ -x "$sdk/arm-zephyr-eabi/bin/arm-zephyr-eabi-gcc" && -f "$sdk/sdk_version" &&
          ( -d "$sdk/sysroots" || "$sdk" != "$local_dir/zephyr-sdk-0.17.2" ) ]]; then
        return
    fi
    if [[ "$sdk" != "$local_dir/zephyr-sdk-0.17.2" ]]; then
        echo "Invalid ZEPHYR_SDK_INSTALL_DIR: $sdk" >&2
        exit 1
    fi
    arch=$(uname -m)
    case "$(uname -s)-$arch" in
        Linux-x86_64|Linux-aarch64) ;;
        *) echo "Set ZEPHYR_SDK_INSTALL_DIR to an installed ARM Zephyr SDK" >&2; exit 1 ;;
    esac
    mkdir -p "$local_dir/downloads"
    fetch_sdk "zephyr-sdk-0.17.2_linux-${arch}_minimal.tar.xz" "$local_dir"
    fetch_sdk "toolchain_linux-${arch}_arm-zephyr-eabi.tar.xz" "$sdk"
    (cd "$sdk" && ./setup.sh -h)
}

install_idlc() {
    if [[ -x "$cyclone/bin/idlc" && -f "$cyclone/lib/libcycloneddsidlcxx.so" ]]; then
        return
    fi
    if [[ "$cyclone" != "$local_dir/host" ]]; then
        echo "CYCLONE_PREFIX must contain idlc and libcycloneddsidlcxx.so" >&2
        exit 1
    fi
    clone_release "$local_dir/cyclonedds" eclipse-cyclonedds/cyclonedds 11.1.0
    local options=(-G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$cyclone"
                   -DCMAKE_INSTALL_LIBDIR=lib -DBUILD_SHARED_LIBS=ON)
    cmake -S "$local_dir/cyclonedds" -B "$local_dir/core-build" "${options[@]}" \
        -DBUILD_IDLC=ON -DENABLE_ICEORYX=OFF -DENABLE_SSL=OFF -DENABLE_SECURITY=OFF
    cmake --build "$local_dir/core-build" --target install -j "$jobs"
    cmake -S "$cdr" -B "$local_dir/cxx-build" "${options[@]}" \
        -DCMAKE_PREFIX_PATH="$cyclone" -DBUILD_IDLCPP_GENERATOR=ON
    cmake --build "$local_dir/cxx-build" --target idlcxx -j "$jobs"
    cmake --install "$local_dir/cxx-build/src/idlcxx" --component dev
}

git -C "$root" submodule update --init data_types/src/ros-data-types-cyclonedds
if [[ ! -x "$local_dir/venv/bin/python" ]]; then
    python3 -m venv "$local_dir/venv"
fi
python -m pip install west==1.5.0 ninja==1.13.0
clone_release "$pico" eclipse-zenoh/zenoh-pico 1.9.0
clone_release "$cdr" eclipse-cyclonedds/cyclonedds-cxx 11.1.0
install_sdk
install_idlc
if [[ ! -f "$ws/.west/config" ]]; then
    west init --mr v4.2.0 -o=--depth=1 "$ws"
fi
cd "$ws"
west update --narrow -o=--depth=1 hal_stm32 cmsis cmsis_6
python -m pip install -r zephyr/scripts/requirements-base.txt
echo "LWRCL Zephyr environment ready in $local_dir"
