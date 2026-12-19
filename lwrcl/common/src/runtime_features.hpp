#pragma once

// Include once after the transport defines Node. Each feature owns its
// dependencies, private storage and Node method implementations.
#if LWRCL_HAS_PARAMETER_SERVICES
#include "core/parameter_msg.hpp"
namespace lwrcl
{
#include "parameter_services.inc"
}
#else
namespace lwrcl
{
#include "parameter_services_disabled.inc"
}
#endif

#if LWRCL_HAS_SIM_TIME
#include "sim_time_support.hpp"
namespace lwrcl
{
#include "node_sim_time.inc"
}
#else
namespace lwrcl
{
#include "node_clock.inc"
}
#endif
