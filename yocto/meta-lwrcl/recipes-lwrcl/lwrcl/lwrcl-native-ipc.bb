# Avoid BitBake's reserved -native suffix for this target package.
LWRCL_BACKEND = "native"
require lwrcl.inc
require recipes-connectivity/zenoh/zenoh.inc

# Only the standalone CDR files live under ZENOH_PREFIX in this sysroot.
DEPENDS += "lwrcl-cdr cyclonedds-native cyclonedds-cxx-native python3-native"
LWRCL_DATA_TYPES_ARGS = " \
    -DDDS_PREFIX=${LWRCL_STAGE_PREFIX} \
    -DIDLC_REAL_EXECUTABLE=${STAGING_BINDIR_NATIVE}/idlc \
    -DCycloneDDS_DIR=${LWRCL_STAGE_PREFIX}/lib/cmake/CycloneDDS \
    -DCycloneDDS-CXX_DIR=${LWRCL_STAGE_PREFIX}/lib/cmake/CycloneDDS-CXX \
"

do_compile() {
    rm -rf "${LWRCL_STAGE}"
    install -d "${LWRCL_STAGE_PREFIX}"
    cp -R "${STAGING_DIR_HOST}${ZENOH_PREFIX}/." "${LWRCL_STAGE_PREFIX}/"
    lwrcl_cmake_step libraries libraries/src/yaml-cpp native ${LWRCL_LIBRARIES_ARGS}
    lwrcl_cmake_step data_types data_types cyclonedds ${LWRCL_DATA_TYPES_ARGS}
    lwrcl_cmake_step lwrcl lwrcl native ${LWRCL_LWRCL_ARGS}
}
