# Called after the NDK clang and API level have been selected.
lwrcl_android_zenoh_flags() {
  local work="$1" compat symbol
  ZENOHC_RUSTFLAGS="-C link-arg=-Wl,-soname,libzenohc.so -C link-arg=-Wl,-z,defs"
  if (( ANDROID_API < 24 )); then
    mkdir -p "$work"
    compat="$work/zenoh-compat-${ANDROID_ABI}-${ANDROID_API}.o"
    "$CLANG" -std=c11 -D_GNU_SOURCE -fPIC -fvisibility=hidden -Wall -Werror -O2 -c \
      "$SCRIPT_DIR/android_zenoh_compat.c" -o "$compat" || return 1
    ZENOHC_RUSTFLAGS+=" -C link-arg=$compat"
    for symbol in getifaddrs freeifaddrs; do
      ZENOHC_RUSTFLAGS+=" -C link-arg=-Wl,--wrap=$symbol"
    done
    if (( ANDROID_API < 21 )); then
      for symbol in epoll_create1 signal dl_iterate_phdr; do
        ZENOHC_RUSTFLAGS+=" -C link-arg=-Wl,--wrap=$symbol"
      done
    fi
  fi
  case "$ANDROID_ABI" in
    arm64-v8a|x86_64) ZENOHC_RUSTFLAGS+=" -C link-arg=-Wl,-z,max-page-size=16384" ;;
  esac
}
