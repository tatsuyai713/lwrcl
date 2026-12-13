LWRCL_BACKEND = "zenoh"
require lwrcl.inc
require recipes-connectivity/zenoh/zenoh.inc

DEPENDS += "zenoh-c zenoh-cpp lwrcl-cdr cyclonedds-native cyclonedds-cxx-native python3-native"

LWRCL_ZENOH_PREFIX = "${STAGING_DIR_HOST}${ZENOH_PREFIX}"

# Message types are generated with idlc and built against lwrcl-cdr, through
# its CycloneDDS stub packages (build_data_types.sh does the same).
LWRCL_DATA_TYPES_BACKEND = "cyclonedds"
LWRCL_DATA_TYPES_ARGS = " \
    -DDDS_PREFIX=${LWRCL_ZENOH_PREFIX} \
    -DIDLC_REAL_EXECUTABLE=${STAGING_BINDIR_NATIVE}/idlc \
    -DCMAKE_PREFIX_PATH=${LWRCL_ZENOH_PREFIX}/lib/cmake \
    -DCycloneDDS_DIR=${LWRCL_ZENOH_PREFIX}/lib/cmake/CycloneDDS \
    -DCycloneDDS-CXX_DIR=${LWRCL_ZENOH_PREFIX}/lib/cmake/CycloneDDS-CXX \
"
LWRCL_LIBRARIES_ARGS += "-DZENOH_PREFIX=${LWRCL_ZENOH_PREFIX}"
LWRCL_LWRCL_ARGS += " \
    -DZENOH_PREFIX=${LWRCL_ZENOH_PREFIX} \
    -DCMAKE_PREFIX_PATH=${LWRCL_ZENOH_PREFIX}/lib/cmake \
"
# libzenohc.so lives in /opt/zenoh/lib.
LWRCL_COMMON_ARGS += "-DCMAKE_INSTALL_RPATH='${LWRCL_PREFIX}/lib;${ZENOH_PREFIX}/lib'"
LWRCL_RPATH_LINK += "${STAGING_DIR_HOST}${ZENOH_PREFIX}/lib"
