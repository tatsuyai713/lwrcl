#ifndef LWRCL_CORE_PARAMETER_VALUE_HPP_
#define LWRCL_CORE_PARAMETER_VALUE_HPP_

// rclcpp::ParameterValue: the type and value of a parameter, without a name. Header-only; included
// at the end of parameter.hpp. The value is kept in a nameless lwrcl::Parameter, so get<T>() can
// return references as rclcpp does.
//
// to_value_msg() and the message constructor work with any class that has the
// rcl_interfaces/msg/ParameterValue fields (the generated message class by default), so this header
// does not include, or make programs link, the rcl_interfaces message library.

#include <cstdint>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "parameter.hpp"

namespace rcl_interfaces
{
  namespace msg
  {
    class ParameterValue;
  } // namespace msg
} // namespace rcl_interfaces

namespace lwrcl
{
  namespace detail
  {
    template <class T, class = void>
    struct is_parameter_value_msg : std::false_type
    {
    };
    template <class T>
    struct is_parameter_value_msg<T, std::void_t<decltype(std::declval<const T &>().type),
                                                 decltype(std::declval<const T &>().bool_value),
                                                 decltype(std::declval<const T &>().integer_array_value),
                                                 decltype(std::declval<const T &>().string_array_value)>>
        : std::true_type
    {
    };
  } // namespace detail

  class ParameterValue
  {
  public:
    ParameterValue() = default;

    // From an rcl_interfaces::msg::ParameterValue.
    template <class Msg, std::enable_if_t<detail::is_parameter_value_msg<Msg>::value, int> = 0>
    explicit ParameterValue(const Msg &value) : value_(from_msg(value))
    {
    }

    explicit ParameterValue(const bool bool_value) : value_(std::string(), bool_value) {}
    explicit ParameterValue(const int int_value) : value_(std::string(), static_cast<int64_t>(int_value)) {}
    explicit ParameterValue(const int64_t int_value) : value_(std::string(), int_value) {}
    explicit ParameterValue(const float double_value) : value_(std::string(), static_cast<double>(double_value)) {}
    explicit ParameterValue(const double double_value) : value_(std::string(), double_value) {}
    explicit ParameterValue(const std::string &string_value) : value_(std::string(), string_value) {}
    explicit ParameterValue(const char *string_value) : value_(std::string(), std::string(string_value)) {}
    explicit ParameterValue(const std::vector<uint8_t> &byte_array_value) : value_(std::string(), byte_array_value) {}
    explicit ParameterValue(const std::vector<bool> &bool_array_value) : value_(std::string(), bool_array_value) {}
    explicit ParameterValue(const std::vector<int> &int_array_value)
        : value_(std::string(), std::vector<int64_t>(int_array_value.begin(), int_array_value.end()))
    {
    }
    explicit ParameterValue(const std::vector<int64_t> &int_array_value) : value_(std::string(), int_array_value) {}
    explicit ParameterValue(const std::vector<float> &double_array_value)
        : value_(std::string(), std::vector<double>(double_array_value.begin(), double_array_value.end()))
    {
    }
    explicit ParameterValue(const std::vector<double> &double_array_value) : value_(std::string(), double_array_value) {}
    explicit ParameterValue(const std::vector<std::string> &string_array_value)
        : value_(std::string(), string_array_value)
    {
    }

    ParameterType get_type() const { return value_.get_type(); }

    template <class Msg = rcl_interfaces::msg::ParameterValue>
    Msg to_value_msg() const
    {
      Msg m;
      m.type = static_cast<uint8_t>(get_type());
      switch (get_type())
      {
      case PARAMETER_BOOL: m.bool_value = ref<bool>(PARAMETER_BOOL); break;
      case PARAMETER_INTEGER: m.integer_value = ref<int64_t>(PARAMETER_INTEGER); break;
      case PARAMETER_DOUBLE: m.double_value = ref<double>(PARAMETER_DOUBLE); break;
      case PARAMETER_STRING: m.string_value = ref<std::string>(PARAMETER_STRING); break;
      case PARAMETER_BYTE_ARRAY: assign(m.byte_array_value, ref<std::vector<uint8_t>>(PARAMETER_BYTE_ARRAY)); break;
      case PARAMETER_BOOL_ARRAY: assign(m.bool_array_value, ref<std::vector<bool>>(PARAMETER_BOOL_ARRAY)); break;
      case PARAMETER_INTEGER_ARRAY: assign(m.integer_array_value, ref<std::vector<int64_t>>(PARAMETER_INTEGER_ARRAY)); break;
      case PARAMETER_DOUBLE_ARRAY: assign(m.double_array_value, ref<std::vector<double>>(PARAMETER_DOUBLE_ARRAY)); break;
      case PARAMETER_STRING_ARRAY: assign(m.string_array_value, ref<std::vector<std::string>>(PARAMETER_STRING_ARRAY)); break;
      default: m.type = PARAMETER_NOT_SET; break;
      }
      return m;
    }

    bool operator==(const ParameterValue &rhs) const { return value_ == rhs.value_; }
    bool operator!=(const ParameterValue &rhs) const { return !(*this == rhs); }

    // get<ParameterType>(): throws ParameterTypeException on a type mismatch.
    template <ParameterType type>
    const auto &get() const
    {
      if constexpr (type == PARAMETER_BOOL) return ref<bool>(type);
      else if constexpr (type == PARAMETER_INTEGER) return ref<int64_t>(type);
      else if constexpr (type == PARAMETER_DOUBLE) return ref<double>(type);
      else if constexpr (type == PARAMETER_STRING) return ref<std::string>(type);
      else if constexpr (type == PARAMETER_BYTE_ARRAY) return ref<std::vector<uint8_t>>(type);
      else if constexpr (type == PARAMETER_BOOL_ARRAY) return ref<std::vector<bool>>(type);
      else if constexpr (type == PARAMETER_INTEGER_ARRAY) return ref<std::vector<int64_t>>(type);
      else if constexpr (type == PARAMETER_DOUBLE_ARRAY) return ref<std::vector<double>>(type);
      else if constexpr (type == PARAMETER_STRING_ARRAY) return ref<std::vector<std::string>>(type);
      else
      {
        static_assert(type == PARAMETER_BOOL, "get<PARAMETER_NOT_SET>() is not supported");
        return ref<bool>(type);
      }
    }

    // get<T>() as rclcpp: integral types read as int64_t, floating point types as double, vectors
    // of int / int64_t as std::vector<int64_t>, vectors of float / double as std::vector<double>.
    template <class T>
    const auto &get() const
    {
      using V = std::decay_t<T>;
      if constexpr (std::is_same<V, bool>::value) return get<PARAMETER_BOOL>();
      else if constexpr (std::is_integral<V>::value) return get<PARAMETER_INTEGER>();
      else if constexpr (std::is_floating_point<V>::value) return get<PARAMETER_DOUBLE>();
      else if constexpr (std::is_convertible<V, std::string>::value) return get<PARAMETER_STRING>();
      else if constexpr (std::is_same<V, std::vector<uint8_t>>::value) return get<PARAMETER_BYTE_ARRAY>();
      else if constexpr (std::is_same<V, std::vector<bool>>::value) return get<PARAMETER_BOOL_ARRAY>();
      else if constexpr (std::is_same<V, std::vector<int>>::value || std::is_same<V, std::vector<int64_t>>::value)
        return get<PARAMETER_INTEGER_ARRAY>();
      else if constexpr (std::is_same<V, std::vector<float>>::value || std::is_same<V, std::vector<double>>::value)
        return get<PARAMETER_DOUBLE_ARRAY>();
      else if constexpr (std::is_same<V, std::vector<std::string>>::value) return get<PARAMETER_STRING_ARRAY>();
      else
      {
        static_assert(std::is_same<V, bool>::value, "Unsupported parameter type");
        return get<PARAMETER_BOOL>();
      }
    }

  private:
    friend class Parameter;
    friend std::string to_string(const ParameterValue &value);

    explicit ParameterValue(Parameter value) : value_(std::move(value)) {}

    template <class V>
    const V &ref(ParameterType expected) const
    {
      if (value_.type_ != expected) throw ParameterTypeException(expected, value_.type_);
      return std::get<V>(value_.value_);
    }

    template <class To, class From>
    static void assign(To &to, const From &from)
    {
      to.assign(from.begin(), from.end());
    }

    template <class Msg>
    static Parameter from_msg(const Msg &v)
    {
      const std::string name;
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

    Parameter value_;
  };

  // As rclcpp::to_string(const ParameterValue &): "not set", "true", "42", "[1, 2]", ...
  inline std::string to_string(const ParameterValue &value)
  {
    return value.value_.value_to_string();
  }

  inline Parameter::Parameter(const std::string &name, const ParameterValue &value) : Parameter(value.value_)
  {
    name_ = name;
  }

  inline ParameterValue Parameter::get_parameter_value() const
  {
    Parameter nameless(*this);
    nameless.name_.clear();
    return ParameterValue(std::move(nameless));
  }
} // namespace lwrcl

#endif // LWRCL_CORE_PARAMETER_VALUE_HPP_
