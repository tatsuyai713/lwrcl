#pragma once

// What the rclcpp parameter services and /parameter_events use inside LWRCL.
// The messages and services are the generated rcl_interfaces classes (data types package), so their
// DDS type names, CDR and REP-2016 type hashes are those of ROS 2 Jazzy without any table here.
//
// The one thing defined here is LWRCL's own Native multiplexing call, NativeParameterCall: on Native
// the six services share one service per node ("<node>/_lwrcl_parameters"), so that a node costs
// one Native subscription (one socket, one poll per executor pass) instead of six. It is not a ROS
// interface (no ROS peer ever sees it, Native is LWRCL-only), so it has no place in the data types;
// its payload is the CDR of the generated rcl_interfaces request/response.

#include <cstdint>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

#ifdef LWRCL_NATIVE_IPC
#include <dds/topic/TopicTraits.hpp>
#include <org/eclipse/cyclonedds/core/cdr/basic_cdr_ser.hpp>
#endif

#include "rcl_interfaces/msg/parameter_event.hpp"
#include "rcl_interfaces/srv/describe_parameters.hpp"
#include "rcl_interfaces/srv/get_parameter_types.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "rcl_interfaces/srv/list_parameters.hpp"
#include "rcl_interfaces/srv/set_parameters.hpp"
#include "rcl_interfaces/srv/set_parameters_atomically.hpp"
#ifdef LWRCL_FAST_DDS_HEADER_HPP_
#include "parameter_type_support.hpp"
#endif

namespace lwrcl
{
  namespace parameter_wire
  {
    // Some generators emit the request and response without a service umbrella.
    template<class Req, class Res>
    struct Method { using Request = Req; using Response = Res; };
    using DescribeParameters = Method<::rcl_interfaces::srv::DescribeParameters_Request, ::rcl_interfaces::srv::DescribeParameters_Response>;
    using GetParameterTypes = Method<::rcl_interfaces::srv::GetParameterTypes_Request, ::rcl_interfaces::srv::GetParameterTypes_Response>;
    using GetParameters = Method<::rcl_interfaces::srv::GetParameters_Request, ::rcl_interfaces::srv::GetParameters_Response>;
    using ListParameters = Method<::rcl_interfaces::srv::ListParameters_Request, ::rcl_interfaces::srv::ListParameters_Response>;
    using SetParameters = Method<::rcl_interfaces::srv::SetParameters_Request, ::rcl_interfaces::srv::SetParameters_Response>;
    using SetParametersAtomically = Method<::rcl_interfaces::srv::SetParametersAtomically_Request, ::rcl_interfaces::srv::SetParametersAtomically_Response>;

    // Native only: kind is a ParameterServiceKind; payload is the encapsulated CDR of the request/response.
    struct NativeParameterCall_Request
    {
      using SharedPtr = std::shared_ptr<NativeParameterCall_Request>;
      using ConstSharedPtr = std::shared_ptr<const NativeParameterCall_Request>;
      uint8_t kind = 0;
      std::vector<uint8_t> payload;
    };
    struct NativeParameterCall_Response
    {
      using SharedPtr = std::shared_ptr<NativeParameterCall_Response>;
      using ConstSharedPtr = std::shared_ptr<const NativeParameterCall_Response>;
      std::vector<uint8_t> payload;
    };
    struct NativeParameterCall
    {
      using Request = NativeParameterCall_Request;
      using Response = NativeParameterCall_Response;
    };

    enum ParameterServiceKind : uint8_t
    {
      kDescribeParameters = 1,
      kGetParameterTypes = 2,
      kGetParameters = 3,
      kListParameters = 4,
      kSetParameters = 5,
      kSetParametersAtomically = 6
    };
    template <class Service>
    struct service_kind;
    template <>
    struct service_kind<DescribeParameters> : std::integral_constant<uint8_t, kDescribeParameters>
    {
      static constexpr const char *name = "describe_parameters";
    };
    template <>
    struct service_kind<GetParameterTypes> : std::integral_constant<uint8_t, kGetParameterTypes>
    {
      static constexpr const char *name = "get_parameter_types";
    };
    template <>
    struct service_kind<GetParameters> : std::integral_constant<uint8_t, kGetParameters>
    {
      static constexpr const char *name = "get_parameters";
    };
    template <>
    struct service_kind<ListParameters> : std::integral_constant<uint8_t, kListParameters>
    {
      static constexpr const char *name = "list_parameters";
    };
    template <>
    struct service_kind<SetParameters> : std::integral_constant<uint8_t, kSetParameters>
    {
      static constexpr const char *name = "set_parameters";
    };
    template <>
    struct service_kind<SetParametersAtomically>
        : std::integral_constant<uint8_t, kSetParametersAtomically>
    {
      static constexpr const char *name = "set_parameters_atomically";
    };
    inline const char *native_parameter_service_suffix() { return "/_lwrcl_parameters"; }

    template <class T>
    using is_native_call = std::integral_constant<bool, std::is_same<T, NativeParameterCall_Request>::value ||
                                                            std::is_same<T, NativeParameterCall_Response>::value>;
  } // namespace parameter_wire
} // namespace lwrcl

#ifdef LWRCL_NATIVE_IPC
namespace org
{
  namespace eclipse
  {
    namespace cyclonedds
    {
      namespace topic
      {
        template <>
        constexpr const char *TopicTraits<::lwrcl::parameter_wire::NativeParameterCall_Request>::getTypeName()
        {
          return "lwrcl::srv::dds_::NativeParameterCall_Request_";
        }
        template <>
        constexpr bool TopicTraits<::lwrcl::parameter_wire::NativeParameterCall_Request>::isSelfContained() { return false; }
        template <>
        constexpr bool TopicTraits<::lwrcl::parameter_wire::NativeParameterCall_Request>::isKeyless() { return true; }
        template <>
        constexpr const char *TopicTraits<::lwrcl::parameter_wire::NativeParameterCall_Response>::getTypeName()
        {
          return "lwrcl::srv::dds_::NativeParameterCall_Response_";
        }
        template <>
        constexpr bool TopicTraits<::lwrcl::parameter_wire::NativeParameterCall_Response>::isSelfContained() { return false; }
        template <>
        constexpr bool TopicTraits<::lwrcl::parameter_wire::NativeParameterCall_Response>::isKeyless() { return true; }
      } // namespace topic

      namespace core
      {
        namespace cdr
        {
          namespace lwrcl_native_call
          {
            template <class S>
            bool bytes_out(S &s, const std::vector<uint8_t> &v, bool moving)
            {
              const uint32_t n = static_cast<uint32_t>(v.size());
              if (moving ? !move(s, n) : !write(s, n)) return false;
              if (n == 0) return true;
              return moving ? move(s, v[0], n) : write(s, v[0], n);
            }
          } // namespace lwrcl_native_call

          // CDR (XCDR1, final) of the two structs: [uint8 kind,] sequence<octet> payload.
          // Entry points used by lwrcl::Serialization<T> (key argument: key_mode or bool, by Cyclone version).
          template <class S, class T, class K,
                    std::enable_if_t<std::is_base_of<cdr_stream, S>::value &&
                                         ::lwrcl::parameter_wire::is_native_call<T>::value,
                                     bool> = true>
          bool write(S &str, const T &instance, K key)
          {
            str.set_mode(cdr_stream::stream_mode::write, key);
            if constexpr (std::is_same<T, ::lwrcl::parameter_wire::NativeParameterCall_Request>::value)
              if (!write(str, instance.kind)) return false;
            return lwrcl_native_call::bytes_out(str, instance.payload, false);
          }
          template <class S, class T, class K,
                    std::enable_if_t<std::is_base_of<cdr_stream, S>::value &&
                                         ::lwrcl::parameter_wire::is_native_call<T>::value,
                                     bool> = true>
          bool move(S &str, const T &instance, K key)
          {
            str.set_mode(cdr_stream::stream_mode::move, key);
            if constexpr (std::is_same<T, ::lwrcl::parameter_wire::NativeParameterCall_Request>::value)
              if (!move(str, instance.kind)) return false;
            return lwrcl_native_call::bytes_out(str, instance.payload, true);
          }
          template <class S, class T, class K,
                    std::enable_if_t<std::is_base_of<cdr_stream, S>::value &&
                                         ::lwrcl::parameter_wire::is_native_call<T>::value,
                                     bool> = true>
          bool read(S &str, T &instance, K key)
          {
            str.set_mode(cdr_stream::stream_mode::read, key);
            if constexpr (std::is_same<T, ::lwrcl::parameter_wire::NativeParameterCall_Request>::value)
              if (!read(str, instance.kind)) return false;
            uint32_t n = 0;
            if (!read(str, n) || n > (1u << 26)) return false;  // guards a malformed length
            instance.payload.resize(n);
            return n == 0 || read(str, instance.payload[0], n);
          }
        } // namespace cdr
      } // namespace core
    } // namespace cyclonedds
  } // namespace eclipse
} // namespace org
#endif
