#pragma once

// fastddsgen emits one PubSubTypes file for a combined service IDL.
// Its request and response need separate type mappings in LWRCL.
template<class T> struct ParentTypeTraits;
#define LWRCL_PARAMETER_TYPE(T) \
  template<> struct ParentTypeTraits<rcl_interfaces::srv::T> \
  { using Type = rcl_interfaces::srv::T##PubSubType; }
#define LWRCL_PARAMETER_SERVICE(S) \
  LWRCL_PARAMETER_TYPE(S##_Request); \
  LWRCL_PARAMETER_TYPE(S##_Response)
LWRCL_PARAMETER_SERVICE(DescribeParameters);
LWRCL_PARAMETER_SERVICE(GetParameterTypes);
LWRCL_PARAMETER_SERVICE(GetParameters);
LWRCL_PARAMETER_SERVICE(ListParameters);
LWRCL_PARAMETER_SERVICE(SetParameters);
LWRCL_PARAMETER_SERVICE(SetParametersAtomically);
#undef LWRCL_PARAMETER_SERVICE
#undef LWRCL_PARAMETER_TYPE
