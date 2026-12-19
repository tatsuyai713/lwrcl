#pragma once

#if __has_include(<lwrcl_profile.hpp>)
#include <lwrcl_profile.hpp>
#else
// Source-only consumers (including Zenoh Pico) retain the full API.
#define LWRCL_HAS_MULTI_EXECUTOR 1
#define LWRCL_HAS_GRAPH_DISCOVERY 1
#define LWRCL_HAS_CLOCK_OVERRIDE 1
#define LWRCL_HAS_SIM_TIME 1
#define LWRCL_HAS_PARAMETER_YAML 1
#define LWRCL_HAS_PARAMETER_SERVICES 1
#endif
