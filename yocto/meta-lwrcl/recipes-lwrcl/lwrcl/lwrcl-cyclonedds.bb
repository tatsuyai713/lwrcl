LWRCL_BACKEND = "cyclonedds"
require lwrcl.inc

DEPENDS += "cyclonedds cyclonedds-cxx cyclonedds-native cyclonedds-cxx-native iceoryx python3-native"

# Cyclone DDS is built with the iceoryx PSMX plug-in. lwrcl picks
# ${LWRCL_PREFIX}/etc/cyclonedds-lwrcl.xml (zero-copy) while iox-roudi runs
# and falls back to the network transport otherwise.
LWRCL_ICEORYX_PREFIX = "${STAGING_DIR_HOST}${prefix}"
RRECOMMENDS:${PN} += "iceoryx-roudi"

# idlc (and its C++ back-end) come from the native sysroot; the default
# hints in the data types CMake would look in the build host's /opt.
LWRCL_DATA_TYPES_ARGS = " \
    -DDDS_PREFIX=${LWRCL_DDS_PREFIX} \
    -DIDLC_REAL_EXECUTABLE=${STAGING_BINDIR_NATIVE}/idlc \
"
LWRCL_LWRCL_ARGS += "-DDDS_PREFIX=${LWRCL_DDS_PREFIX}"
LWRCL_LIBRARIES_ARGS += "-DDDS_PREFIX=${LWRCL_DDS_PREFIX}"
