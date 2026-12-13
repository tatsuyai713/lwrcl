# zenoh-c, zenoh-cpp and lwrcl-cdr install into one prefix, as
# scripts/install_zenoh.sh does: lwrcl's zenoh backend finds all three
# through ZENOH_PREFIX, and the CycloneDDS stub CMake packages of lwrcl-cdr
# stay out of /usr, where the real Cyclone DDS lives.
ZENOH_PREFIX = "/opt/zenoh"
