#pragma once

// Conversions between lwrcl::Parameter and the rcl_interfaces Parameter / ParameterValue /
// ParameterEvent layouts (LWRCL's wire types and the generated message classes alike: both have
// the rcl_interfaces fields as public members).

#include <string>
#include <utility>

#include "parameter.hpp"
#include "core/parameter_wire.hpp"

namespace lwrcl
{
  namespace parameter_msg
  {
    template <class Value>
    Parameter parameter_from_value(const std::string &name, const Value &v)
    {
      switch (v.type)
      {
      case PARAMETER_BOOL: return Parameter(name, static_cast<bool>(v.bool_value));
      case PARAMETER_INTEGER: return Parameter(name, static_cast<int64_t>(v.integer_value));
      case PARAMETER_DOUBLE: return Parameter(name, static_cast<double>(v.double_value));
      case PARAMETER_STRING: return Parameter(name, std::string(v.string_value));
      case PARAMETER_BYTE_ARRAY:
        return Parameter(name, std::vector<uint8_t>(v.byte_array_value.begin(), v.byte_array_value.end()));
      case PARAMETER_BOOL_ARRAY:
        return Parameter(name, std::vector<bool>(v.bool_array_value.begin(), v.bool_array_value.end()));
      case PARAMETER_INTEGER_ARRAY:
        return Parameter(name, std::vector<int64_t>(v.integer_array_value.begin(), v.integer_array_value.end()));
      case PARAMETER_DOUBLE_ARRAY:
        return Parameter(name, std::vector<double>(v.double_array_value.begin(), v.double_array_value.end()));
      case PARAMETER_STRING_ARRAY:
        return Parameter(name, std::vector<std::string>(v.string_array_value.begin(), v.string_array_value.end()));
      default: return Parameter(name);
      }
    }

    template <class Value>
    Value value_from_parameter(const Parameter &p)
    {
      Value v;
      v.type = static_cast<uint8_t>(p.get_type());
      switch (p.get_type())
      {
      case PARAMETER_BOOL: v.bool_value = p.as_bool(); break;
      case PARAMETER_INTEGER: v.integer_value = p.as_int(); break;
      case PARAMETER_DOUBLE: v.double_value = p.as_double(); break;
      case PARAMETER_STRING: v.string_value = p.as_string(); break;
      case PARAMETER_BYTE_ARRAY: { auto a = p.as_byte_array(); v.byte_array_value.assign(a.begin(), a.end()); break; }
      case PARAMETER_BOOL_ARRAY: { auto a = p.as_bool_array(); v.bool_array_value.assign(a.begin(), a.end()); break; }
      case PARAMETER_INTEGER_ARRAY: { auto a = p.as_integer_array(); v.integer_array_value.assign(a.begin(), a.end()); break; }
      case PARAMETER_DOUBLE_ARRAY: { auto a = p.as_double_array(); v.double_array_value.assign(a.begin(), a.end()); break; }
      case PARAMETER_STRING_ARRAY: { auto a = p.as_string_array(); v.string_array_value.assign(a.begin(), a.end()); break; }
      default: v.type = PARAMETER_NOT_SET; break;
      }
      return v;
    }

    template <class Msg>
    Msg parameter_to_msg(const Parameter &p)
    {
      Msg m;
      m.name = p.get_name();
      m.value = value_from_parameter<std::decay_t<decltype(m.value)>>(p);
      return m;
    }

    template <class Msg>
    Parameter parameter_from_msg(const Msg &m)
    {
      return parameter_from_value(m.name, m.value);
    }

    // A ParameterEvent in another layout (e.g. the wire type -> the generated message class).
    template <class To, class From>
    To convert_event(const From &from)
    {
      To to;
      to.stamp.sec = from.stamp.sec;
      to.stamp.nanosec = from.stamp.nanosec;
      to.node = from.node;
      auto copy = [](auto &out, const auto &in) {
        using P = typename std::decay_t<decltype(out)>::value_type;
        out.clear();
        for (const auto &p : in) out.push_back(parameter_to_msg<P>(parameter_from_msg(p)));
      };
      copy(to.new_parameters, from.new_parameters);
      copy(to.changed_parameters, from.changed_parameters);
      copy(to.deleted_parameters, from.deleted_parameters);
      return to;
    }
  } // namespace parameter_msg
} // namespace lwrcl
