LWRCL_BACKEND = "fastdds"
# Same prefix as build_lwrcl.sh (not /opt/fastdds-libs).
LWRCL_PREFIX = "/opt/fast-dds-libs"
require lwrcl.inc

DEPENDS += "fastdds fastcdr foonathan-memory fastdds-tinyxml2 fastddsgen-native python3-native"

LWRCL_DATA_TYPES_ARGS = "-DDDS_PREFIX=${LWRCL_DDS_PREFIX}"
LWRCL_LWRCL_ARGS += "-DDDS_PREFIX=${LWRCL_DDS_PREFIX}"

# lwrcl installs its default profile to ${LWRCL_PREFIX}/etc/fastdds.xml, where
# the Fast DDS backend looks for it.
