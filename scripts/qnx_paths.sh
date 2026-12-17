# Shared settings for the four QNX build stages. Source after checking QNX_TARGET.
QNX_ARCH="${QNX_ARCH:-${AUTOSAR_QNX_ARCH:-aarch64le}}"
QNX_ROOT="${QNX_ROOT:-/opt/qnx}"
case "$QNX_ARCH" in
    x86_64|aarch64le) ;;
    *) echo "Unsupported QNX_ARCH: $QNX_ARCH" >&2; exit 1 ;;
esac
export AUTOSAR_QNX_ARCH="$QNX_ARCH"
JOBS="${BUILD_JOBS:-$JOBS}"
QNX_INSTALL=()
if [[ ! -w "$QNX_ROOT" ]] && ! mkdir -p "$QNX_ROOT" 2>/dev/null; then
    QNX_INSTALL=(sudo)
fi
if [[ -d "$QNX_ROOT" && ! -w "$QNX_ROOT" ]]; then
    QNX_INSTALL=(sudo)
fi

qnx_configure() {
    if [[ "$BACKEND" == fastdds || "${ORIGINAL_BACKEND:-$BACKEND}" == vsomeip ]]; then
        CMAKE_ARGS+=(-DENABLE_LIBSTDCXX=OFF)
    fi
    if [[ "$BACKEND" == fastdds || "$BACKEND" == adaptive-autosar ]]; then
        # Keep the SDP C headers after C++ headers for include_next.
        mkdir -p "$BUILD_DIR/ssl"
        ln -sfn "$QNX_TARGET/usr/include/openssl" "$BUILD_DIR/ssl/openssl"
        CMAKE_ARGS+=(
            -DOPENSSL_INCLUDE_DIR="$BUILD_DIR/ssl"
            -DOPENSSL_ROOT_DIR="$QNX_TARGET/$QNX_ARCH/usr"
            -DOPENSSL_CRYPTO_LIBRARY="$QNX_TARGET/$QNX_ARCH/usr/lib/libcrypto.so"
            -DOPENSSL_SSL_LIBRARY="$QNX_TARGET/$QNX_ARCH/usr/lib/libssl.so"
        )
    fi
    cmake "${CMAKE_ARGS[@]}"
}

# Include tf2 command-line tools in the same generated topic table as the apps.
qnx_autosar_sources() {
    local staging="$BUILD_DIR/autosar/sources"
    mkdir -p "$staging"
    rm -rf "$staging/apps" "$staging/lwrcl"
    (
        cd "$SCRIPT_DIR"
        find apps lwrcl/tf2_ros/src -type d \( -name 'build*' -o -name 'install*' -o -name generated \) -prune -o \
            -type f \( -name '*.cpp' -o -name '*.hpp' -o -name '*.h' -o -name '*.cc' -o -name '*.cxx' \) \
            -exec cp --parents -t "$staging" {} +
    )
    echo "$staging"
}

# The generated DDS endpoints default to volatile delivery. Retain the latest
# static transform for listeners that start after static_transform_publisher.
qnx_autosar_tf_qos() {
    local header="$1"
    if grep -q kTransientLocal "$AUTOSAR_AP_PREFIX/include/ara/com/dds/cyclonedds_pubsub.h"; then
        sed -i -E 's@(publisher_|subscriber_)\(topic_name, domain_id\)@\1(topic_name, domain_id, topic_name == "rt/tf_static" ? ara::com::dds::DdsQosProfile::kTransientLocal : ara::com::dds::DdsQosProfile::kReliable)@g' "$header"
    fi
}
