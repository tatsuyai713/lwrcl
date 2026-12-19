#pragma once

// Wire types of the rclcpp parameter services and of /parameter_events (rcl_interfaces), used inside
// LWRCL only (Zenoh and Native backends). They are not the user-facing message classes: they carry
// the DDS type names and the RIHS01 type hashes of ROS 2 Jazzy so that rmw_zenoh_cpp peers
// (`ros2 param`, rclcpp/rclpy nodes) match them, and serialize to the same CDR. Being header-only,
// they need neither the rcl_interfaces message library nor a message-image rebuild.

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <type_traits>
#include <vector>

#include <dds/topic/TopicTraits.hpp>
#include <org/eclipse/cyclonedds/core/cdr/basic_cdr_ser.hpp>

namespace lwrcl
{
  namespace parameter_wire
  {
    template <class F, class... A>
    bool apply_fields(F &f, A &...a)
    {
      return (f(a) && ...);
    }

#define LWRCL_PARAMETER_WIRE_TYPE(T, ...)                                                           \
  using SharedPtr = std::shared_ptr<T>;                                                             \
  using ConstSharedPtr = std::shared_ptr<const T>;                                                  \
  template <class F>                                                                                \
  bool lwrcl_wire_fields(F &f) { return ::lwrcl::parameter_wire::apply_fields(f, __VA_ARGS__); }      \
  template <class F>                                                                                \
  bool lwrcl_wire_fields(F &f) const { return ::lwrcl::parameter_wire::apply_fields(f, __VA_ARGS__); }

    struct ParameterValue
    {
      uint8_t type = 0;
      bool bool_value = false;
      int64_t integer_value = 0;
      double double_value = 0.0;
      std::string string_value;
      std::vector<uint8_t> byte_array_value;
      std::vector<bool> bool_array_value;
      std::vector<int64_t> integer_array_value;
      std::vector<double> double_array_value;
      std::vector<std::string> string_array_value;
      LWRCL_PARAMETER_WIRE_TYPE(ParameterValue, type, bool_value, integer_value, double_value, string_value,
                                byte_array_value, bool_array_value, integer_array_value, double_array_value,
                                string_array_value)
    };

    struct Parameter
    {
      std::string name;
      ParameterValue value;
      LWRCL_PARAMETER_WIRE_TYPE(Parameter, name, value)
    };

    struct SetParametersResult
    {
      bool successful = false;
      std::string reason;
      LWRCL_PARAMETER_WIRE_TYPE(SetParametersResult, successful, reason)
    };

    struct FloatingPointRange
    {
      double from_value = 0.0;
      double to_value = 0.0;
      double step = 0.0;
      LWRCL_PARAMETER_WIRE_TYPE(FloatingPointRange, from_value, to_value, step)
    };

    struct IntegerRange
    {
      int64_t from_value = 0;
      int64_t to_value = 0;
      uint64_t step = 0;
      LWRCL_PARAMETER_WIRE_TYPE(IntegerRange, from_value, to_value, step)
    };

    struct ParameterDescriptor
    {
      std::string name;
      uint8_t type = 0;
      std::string description;
      std::string additional_constraints;
      bool read_only = false;
      bool dynamic_typing = false;
      std::vector<FloatingPointRange> floating_point_range; // <= 1
      std::vector<IntegerRange> integer_range;             // <= 1
      LWRCL_PARAMETER_WIRE_TYPE(ParameterDescriptor, name, type, description, additional_constraints, read_only,
                                dynamic_typing, floating_point_range, integer_range)
    };

    struct ListParametersResult
    {
      std::vector<std::string> names;
      std::vector<std::string> prefixes;
      LWRCL_PARAMETER_WIRE_TYPE(ListParametersResult, names, prefixes)
    };

    struct Time
    {
      int32_t sec = 0;
      uint32_t nanosec = 0;
      LWRCL_PARAMETER_WIRE_TYPE(Time, sec, nanosec)
    };

    struct ParameterEvent
    {
      Time stamp;
      std::string node;
      std::vector<Parameter> new_parameters;
      std::vector<Parameter> changed_parameters;
      std::vector<Parameter> deleted_parameters;
      LWRCL_PARAMETER_WIRE_TYPE(ParameterEvent, stamp, node, new_parameters, changed_parameters, deleted_parameters)
    };

    struct ListParameters_Request
    {
      std::vector<std::string> prefixes;
      uint64_t depth = 0;
      LWRCL_PARAMETER_WIRE_TYPE(ListParameters_Request, prefixes, depth)
    };
    struct ListParameters_Response
    {
      ListParametersResult result;
      LWRCL_PARAMETER_WIRE_TYPE(ListParameters_Response, result)
    };
    struct DescribeParameters_Request
    {
      std::vector<std::string> names;
      LWRCL_PARAMETER_WIRE_TYPE(DescribeParameters_Request, names)
    };
    struct DescribeParameters_Response
    {
      std::vector<ParameterDescriptor> descriptors;
      LWRCL_PARAMETER_WIRE_TYPE(DescribeParameters_Response, descriptors)
    };
    struct GetParameters_Request
    {
      std::vector<std::string> names;
      LWRCL_PARAMETER_WIRE_TYPE(GetParameters_Request, names)
    };
    struct GetParameters_Response
    {
      std::vector<ParameterValue> values;
      LWRCL_PARAMETER_WIRE_TYPE(GetParameters_Response, values)
    };
    struct GetParameterTypes_Request
    {
      std::vector<std::string> names;
      LWRCL_PARAMETER_WIRE_TYPE(GetParameterTypes_Request, names)
    };
    struct GetParameterTypes_Response
    {
      std::vector<uint8_t> types;
      LWRCL_PARAMETER_WIRE_TYPE(GetParameterTypes_Response, types)
    };
    struct SetParameters_Request
    {
      std::vector<Parameter> parameters;
      LWRCL_PARAMETER_WIRE_TYPE(SetParameters_Request, parameters)
    };
    struct SetParameters_Response
    {
      std::vector<SetParametersResult> results;
      LWRCL_PARAMETER_WIRE_TYPE(SetParameters_Response, results)
    };
    struct SetParametersAtomically_Request
    {
      std::vector<Parameter> parameters;
      LWRCL_PARAMETER_WIRE_TYPE(SetParametersAtomically_Request, parameters)
    };
    struct SetParametersAtomically_Response
    {
      SetParametersResult result;
      LWRCL_PARAMETER_WIRE_TYPE(SetParametersAtomically_Response, result)
    };
    // Native only: the six services multiplexed on one service per node ("<node>/_lwrcl_parameters"),
    // so that a node costs one Native subscription (one socket, one poll per executor pass) instead
    // of six. kind is a ParameterServiceKind; payload is the encapsulated CDR of the request/response.
    struct NativeParameterCall_Request
    {
      uint8_t kind = 0;
      std::vector<uint8_t> payload;
      LWRCL_PARAMETER_WIRE_TYPE(NativeParameterCall_Request, kind, payload)
    };
    struct NativeParameterCall_Response
    {
      std::vector<uint8_t> payload;
      LWRCL_PARAMETER_WIRE_TYPE(NativeParameterCall_Response, payload)
    };
#undef LWRCL_PARAMETER_WIRE_TYPE

#define LWRCL_PARAMETER_WIRE_SERVICE(S)                                                             \
  struct S                                                                                          \
  {                                                                                                 \
    using Request = S##_Request;                                                                    \
    using Response = S##_Response;                                                                  \
  };
    LWRCL_PARAMETER_WIRE_SERVICE(ListParameters)
    LWRCL_PARAMETER_WIRE_SERVICE(DescribeParameters)
    LWRCL_PARAMETER_WIRE_SERVICE(GetParameters)
    LWRCL_PARAMETER_WIRE_SERVICE(GetParameterTypes)
    LWRCL_PARAMETER_WIRE_SERVICE(SetParameters)
    LWRCL_PARAMETER_WIRE_SERVICE(SetParametersAtomically)
    LWRCL_PARAMETER_WIRE_SERVICE(NativeParameterCall)
#undef LWRCL_PARAMETER_WIRE_SERVICE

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
    struct service_kind<SetParametersAtomically> : std::integral_constant<uint8_t, kSetParametersAtomically>
    {
      static constexpr const char *name = "set_parameters_atomically";
    };
    inline const char *native_parameter_service_suffix() { return "/_lwrcl_parameters"; }

    // The wire types (and only these) get the CDR entry points below.
    template <class T>
    using is_wire_type = std::integral_constant<
        bool, std::is_class<T>::value &&
                  (std::is_same<T, ParameterValue>::value || std::is_same<T, Parameter>::value ||
                   std::is_same<T, SetParametersResult>::value || std::is_same<T, FloatingPointRange>::value ||
                   std::is_same<T, IntegerRange>::value || std::is_same<T, ParameterDescriptor>::value ||
                   std::is_same<T, ListParametersResult>::value || std::is_same<T, Time>::value ||
                   std::is_same<T, ParameterEvent>::value || std::is_same<T, ListParameters_Request>::value ||
                   std::is_same<T, ListParameters_Response>::value ||
                   std::is_same<T, DescribeParameters_Request>::value ||
                   std::is_same<T, DescribeParameters_Response>::value ||
                   std::is_same<T, GetParameters_Request>::value || std::is_same<T, GetParameters_Response>::value ||
                   std::is_same<T, GetParameterTypes_Request>::value ||
                   std::is_same<T, GetParameterTypes_Response>::value ||
                   std::is_same<T, SetParameters_Request>::value || std::is_same<T, SetParameters_Response>::value ||
                   std::is_same<T, SetParametersAtomically_Request>::value ||
                   std::is_same<T, SetParametersAtomically_Response>::value ||
                   std::is_same<T, NativeParameterCall_Request>::value ||
                   std::is_same<T, NativeParameterCall_Response>::value)>;

    // CDR (XCDR1, final) field visitors over Cyclone's primitive stream functions.
    template <class S>
    struct Writer
    {
      S &s;
      template <class T, std::enable_if_t<std::is_arithmetic<T>::value, int> = 0>
      bool operator()(const T &v) { return org::eclipse::cyclonedds::core::cdr::write(s, v); }
      bool operator()(const std::string &v) { return org::eclipse::cyclonedds::core::cdr::write_string(s, v, 0); }
      bool operator()(const std::vector<bool> &v)
      {
        if (!(*this)(static_cast<uint32_t>(v.size()))) return false;
        for (bool b : v)
          if (!(*this)(b)) return false;
        return true;
      }
      template <class T>
      bool operator()(const std::vector<T> &v)
      {
        if (!(*this)(static_cast<uint32_t>(v.size()))) return false;
        for (const auto &e : v)
          if (!(*this)(e)) return false;
        return true;
      }
      template <class T, std::enable_if_t<is_wire_type<T>::value, int> = 0>
      bool operator()(const T &v) { return v.lwrcl_wire_fields(*this); }
    };

    template <class S>
    struct Mover
    {
      S &s;
      template <class T, std::enable_if_t<std::is_arithmetic<T>::value, int> = 0>
      bool operator()(const T &v) { return org::eclipse::cyclonedds::core::cdr::move(s, v); }
      bool operator()(const std::string &v) { return org::eclipse::cyclonedds::core::cdr::move_string(s, v, 0); }
      bool operator()(const std::vector<bool> &v)
      {
        if (!(*this)(static_cast<uint32_t>(v.size()))) return false;
        for (bool b : v)
          if (!(*this)(b)) return false;
        return true;
      }
      template <class T>
      bool operator()(const std::vector<T> &v)
      {
        if (!(*this)(static_cast<uint32_t>(v.size()))) return false;
        for (const auto &e : v)
          if (!(*this)(e)) return false;
        return true;
      }
      template <class T, std::enable_if_t<is_wire_type<T>::value, int> = 0>
      bool operator()(const T &v) { return v.lwrcl_wire_fields(*this); }
    };

    template <class S>
    struct Reader
    {
      S &s;
      // Guards against absurd lengths in a malformed message (nothing here is that large).
      static constexpr uint32_t kMaxElements = 1u << 24;
      template <class T, std::enable_if_t<std::is_arithmetic<T>::value, int> = 0>
      bool operator()(T &v) { return org::eclipse::cyclonedds::core::cdr::read(s, v); }
      bool operator()(std::string &v) { return org::eclipse::cyclonedds::core::cdr::read_string(s, v, 0); }
      bool operator()(std::vector<bool> &v)
      {
        uint32_t n = 0;
        if (!(*this)(n) || n > kMaxElements) return false;
        v.assign(n, false);
        for (uint32_t i = 0; i < n; ++i)
        {
          bool b = false;
          if (!(*this)(b)) return false;
          v[i] = b;
        }
        return true;
      }
      template <class T>
      bool operator()(std::vector<T> &v)
      {
        uint32_t n = 0;
        if (!(*this)(n) || n > kMaxElements) return false;
        v.clear();
        v.resize(n);
        for (auto &e : v)
          if (!(*this)(e)) return false;
        return true;
      }
      template <class T, std::enable_if_t<is_wire_type<T>::value, int> = 0>
      bool operator()(T &v) { return v.lwrcl_wire_fields(*this); }
    };

    // ROS 2 Jazzy type hashes (rcl_interfaces/**/*.json, REP-2016 RIHS01).
    struct TypeInfo
    {
      const char *dds_name;
      const char *hash;
    };
    inline const TypeInfo (&type_infos())[7]
    {
      static const TypeInfo infos[7] = {
          {"rcl_interfaces::msg::dds_::ParameterEvent_",
           "RIHS01_043e627780fcad87a22d225bc2a037361dba713fca6a6b9f4b869a5aa0393204"},
          {"rcl_interfaces::srv::dds_::ListParameters_",
           "RIHS01_3e6062bfbb27bfb8730d4cef2558221f51a11646d78e7bb30a1e83afac3aad9d"},
          {"rcl_interfaces::srv::dds_::DescribeParameters_",
           "RIHS01_845b484d71eb0673dae682f2e3ba3c4851a65a3dcfb97bddd82c5b57e91e4cff"},
          {"rcl_interfaces::srv::dds_::GetParameters_",
           "RIHS01_bf9803d5c74cf989a5de3e0c2e99444599a627c7ff75f97b8c05b01003675cbc"},
          {"rcl_interfaces::srv::dds_::GetParameterTypes_",
           "RIHS01_da199c878688b3e530bdfe3ca8f74cb9fa0c303101e980a9e8f260e25e1c80ca"},
          {"rcl_interfaces::srv::dds_::SetParameters_",
           "RIHS01_56eed9a67e169f9cb6c1f987bc88f868c14a8fc9f743a263bc734c154015d7e0"},
          {"rcl_interfaces::srv::dds_::SetParametersAtomically_",
           "RIHS01_0e192ef259c07fc3c07a13191d27002222e65e00ccec653ca05e856f79285fcd"},
      };
      return infos;
    }

    // rmw_zenoh_cpp matches services and topics by type hash: give the wire types Jazzy's.
    inline void register_type_hashes()
    {
#ifdef LWRCL_ZENOH_TYPE_HASH_HPP_
      static std::once_flag once;
      std::call_once(once, []() {
        for (const auto &info : type_infos()) zenoh_compat::register_type_hash(info.dds_name, info.hash);
      });
#endif
    }
  } // namespace parameter_wire
} // namespace lwrcl

namespace org
{
  namespace eclipse
  {
    namespace cyclonedds
    {
      namespace topic
      {
#define LWRCL_PARAMETER_WIRE_TRAITS(T, NAME)                                                        \
  template <>                                                                                       \
  constexpr const char *TopicTraits<::lwrcl::parameter_wire::T>::getTypeName() { return NAME; }      \
  template <>                                                                                       \
  constexpr bool TopicTraits<::lwrcl::parameter_wire::T>::isSelfContained() { return false; }        \
  template <>                                                                                       \
  constexpr bool TopicTraits<::lwrcl::parameter_wire::T>::isKeyless() { return true; }
        LWRCL_PARAMETER_WIRE_TRAITS(ParameterEvent, "rcl_interfaces::msg::dds_::ParameterEvent_")
        LWRCL_PARAMETER_WIRE_TRAITS(ListParameters_Request, "rcl_interfaces::srv::dds_::ListParameters_Request_")
        LWRCL_PARAMETER_WIRE_TRAITS(ListParameters_Response, "rcl_interfaces::srv::dds_::ListParameters_Response_")
        LWRCL_PARAMETER_WIRE_TRAITS(DescribeParameters_Request, "rcl_interfaces::srv::dds_::DescribeParameters_Request_")
        LWRCL_PARAMETER_WIRE_TRAITS(DescribeParameters_Response, "rcl_interfaces::srv::dds_::DescribeParameters_Response_")
        LWRCL_PARAMETER_WIRE_TRAITS(GetParameters_Request, "rcl_interfaces::srv::dds_::GetParameters_Request_")
        LWRCL_PARAMETER_WIRE_TRAITS(GetParameters_Response, "rcl_interfaces::srv::dds_::GetParameters_Response_")
        LWRCL_PARAMETER_WIRE_TRAITS(GetParameterTypes_Request, "rcl_interfaces::srv::dds_::GetParameterTypes_Request_")
        LWRCL_PARAMETER_WIRE_TRAITS(GetParameterTypes_Response, "rcl_interfaces::srv::dds_::GetParameterTypes_Response_")
        LWRCL_PARAMETER_WIRE_TRAITS(SetParameters_Request, "rcl_interfaces::srv::dds_::SetParameters_Request_")
        LWRCL_PARAMETER_WIRE_TRAITS(SetParameters_Response, "rcl_interfaces::srv::dds_::SetParameters_Response_")
        LWRCL_PARAMETER_WIRE_TRAITS(SetParametersAtomically_Request,
                                    "rcl_interfaces::srv::dds_::SetParametersAtomically_Request_")
        LWRCL_PARAMETER_WIRE_TRAITS(SetParametersAtomically_Response,
                                    "rcl_interfaces::srv::dds_::SetParametersAtomically_Response_")
        LWRCL_PARAMETER_WIRE_TRAITS(NativeParameterCall_Request, "lwrcl::srv::dds_::NativeParameterCall_Request_")
        LWRCL_PARAMETER_WIRE_TRAITS(NativeParameterCall_Response, "lwrcl::srv::dds_::NativeParameterCall_Response_")
#undef LWRCL_PARAMETER_WIRE_TRAITS
      } // namespace topic

      namespace core
      {
        namespace cdr
        {
          // Entry points used by lwrcl::Serialization<T> (key argument: key_mode or bool, by Cyclone version).
          template <class S, class T, class K,
                    std::enable_if_t<std::is_base_of<cdr_stream, S>::value &&
                                         ::lwrcl::parameter_wire::is_wire_type<T>::value,
                                     bool> = true>
          bool write(S &str, const T &instance, K key)
          {
            str.set_mode(cdr_stream::stream_mode::write, key);
            ::lwrcl::parameter_wire::Writer<S> w{str};
            return w(instance);
          }
          template <class S, class T, class K,
                    std::enable_if_t<std::is_base_of<cdr_stream, S>::value &&
                                         ::lwrcl::parameter_wire::is_wire_type<T>::value,
                                     bool> = true>
          bool move(S &str, const T &instance, K key)
          {
            str.set_mode(cdr_stream::stream_mode::move, key);
            ::lwrcl::parameter_wire::Mover<S> m{str};
            return m(instance);
          }
          template <class S, class T, class K,
                    std::enable_if_t<std::is_base_of<cdr_stream, S>::value &&
                                         ::lwrcl::parameter_wire::is_wire_type<T>::value,
                                     bool> = true>
          bool read(S &str, T &instance, K key)
          {
            str.set_mode(cdr_stream::stream_mode::read, key);
            ::lwrcl::parameter_wire::Reader<S> r{str};
            return r(instance);
          }
        } // namespace cdr
      } // namespace core
    } // namespace cyclonedds
  } // namespace eclipse
} // namespace org
