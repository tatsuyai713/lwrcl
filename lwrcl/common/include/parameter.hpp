#ifndef LWRCL_PARAMETER_HPP_
#define LWRCL_PARAMETER_HPP_

#include <cstdint>
#include <mutex>
#include <stdexcept>
#include <type_traits>
#include <string>
#include <unordered_map>
#include <variant>
#include <vector>

namespace lwrcl
{
  // rclcpp::ParameterType (rcl_interfaces/msg/ParameterType values).
  enum ParameterType : uint8_t
  {
    PARAMETER_NOT_SET = 0,
    PARAMETER_BOOL = 1,
    PARAMETER_INTEGER = 2,
    PARAMETER_DOUBLE = 3,
    PARAMETER_STRING = 4,
    PARAMETER_BYTE_ARRAY = 5,
    PARAMETER_BOOL_ARRAY = 6,
    PARAMETER_INTEGER_ARRAY = 7,
    PARAMETER_DOUBLE_ARRAY = 8,
    PARAMETER_STRING_ARRAY = 9
  };

  // "not set", "bool", "integer", "double", "string", "byte_array", ... as rclcpp::to_string().
  std::string to_string(ParameterType type);

  // Thrown by Parameter::as_*() and get_value<T>() on a type mismatch (rclcpp::ParameterTypeException).
  class ParameterTypeException : public std::runtime_error
  {
  public:
    ParameterTypeException(ParameterType expected, ParameterType actual)
        : std::runtime_error("expected [" + to_string(expected) + "] got [" + to_string(actual) + "]")
    {
    }
  };

  // The exceptions of rclcpp::exceptions that the parameter API throws.
  namespace exceptions
  {
    class ParameterNotDeclaredException : public std::runtime_error
    {
      using std::runtime_error::runtime_error;
    };
    class ParameterAlreadyDeclaredException : public std::runtime_error
    {
      using std::runtime_error::runtime_error;
    };
    class InvalidParameterTypeException : public std::runtime_error
    {
    public:
      InvalidParameterTypeException(const std::string &name, const std::string &message)
          : std::runtime_error("parameter '" + name + "' has invalid type: " + message)
      {
      }
    };
    class InvalidParameterValueException : public std::runtime_error
    {
      using std::runtime_error::runtime_error;
    };
    class UninitializedStaticallyTypedParameterException : public std::runtime_error
    {
    public:
      explicit UninitializedStaticallyTypedParameterException(const std::string &name)
          : std::runtime_error("Statically typed parameter '" + name + "' must be initialized.")
      {
      }
    };
    class InvalidParametersException : public std::runtime_error
    {
      using std::runtime_error::runtime_error;
    };
    class ParameterImmutableException : public std::runtime_error
    {
      using std::runtime_error::runtime_error;
    };
    class ParameterModifiedInCallbackException : public std::runtime_error
    {
      using std::runtime_error::runtime_error;
    };
    class ParameterUninitializedException : public std::runtime_error
    {
    public:
      explicit ParameterUninitializedException(const std::string &name)
          : std::runtime_error("parameter '" + name + "' is not initialized")
      {
      }
    };
  } // namespace exceptions

  class ParameterBase
  {
  public:
    virtual ~ParameterBase() = default;
    virtual const std::string &get_name() const = 0;
    virtual std::string as_string() const = 0;

  protected:
    ParameterBase() = default;
  };

  class ParameterValue; // core/parameter_value.hpp (rclcpp::ParameterValue)

  class Parameter : public ParameterBase
  {
  public:
    // Former LWRCL names of the ParameterType values: Parameter::Type::BOOL == PARAMETER_BOOL.
    struct Type
    {
      static constexpr ParameterType BOOL = PARAMETER_BOOL;
      static constexpr ParameterType INT = PARAMETER_INTEGER;
      static constexpr ParameterType DOUBLE = PARAMETER_DOUBLE;
      static constexpr ParameterType STRING = PARAMETER_STRING;
      static constexpr ParameterType BOOL_ARRAY = PARAMETER_BOOL_ARRAY;
      static constexpr ParameterType INT_ARRAY = PARAMETER_INTEGER_ARRAY;
      static constexpr ParameterType DOUBLE_ARRAY = PARAMETER_DOUBLE_ARRAY;
      static constexpr ParameterType STRING_ARRAY = PARAMETER_STRING_ARRAY;
      static constexpr ParameterType BYTE_ARRAY = PARAMETER_BYTE_ARRAY;
      static constexpr ParameterType UNKNOWN = PARAMETER_NOT_SET;
    };

    Parameter();
    explicit Parameter(const std::string &name);
    Parameter(const std::string &name, bool value);
    Parameter(const std::string &name, int value);
    Parameter(const std::string &name, int64_t value);
    Parameter(const std::string &name, double value);
    Parameter(const std::string &name, const std::string &value);
    Parameter(const std::string &name, const char *value);
    Parameter(const std::string &name, const std::vector<bool> &value);
    Parameter(const std::string &name, const std::vector<int> &value);
    Parameter(const std::string &name, const std::vector<int64_t> &value);
    Parameter(const std::string &name, const std::vector<double> &value);
    Parameter(const std::string &name, const std::vector<std::string> &value);
    Parameter(const std::string &name, const std::vector<const char *> &value);
    Parameter(const std::string &name, const std::vector<uint8_t> &value);
    Parameter(const std::string &name, const ParameterValue &value);

    // Other integer and floating point types, and vectors of them, as rclcpp::ParameterValue.
    template <typename T,
              std::enable_if_t<std::is_arithmetic<T>::value && !std::is_same<T, bool>::value &&
                                   !std::is_same<T, int>::value && !std::is_same<T, int64_t>::value &&
                                   !std::is_same<T, double>::value,
                               int> = 0>
    Parameter(const std::string &name, T value)
        : Parameter(name, convert_scalar(value))
    {
    }

    template <typename T,
              std::enable_if_t<std::is_arithmetic<T>::value && !std::is_same<T, bool>::value &&
                                   !std::is_same<T, int>::value && !std::is_same<T, int64_t>::value &&
                                   !std::is_same<T, double>::value && !std::is_same<T, uint8_t>::value,
                               int> = 0>
    Parameter(const std::string &name, const std::vector<T> &value)
        : Parameter(name, convert_vector(value))
    {
    }

    ~Parameter() override = default;

    const std::string &get_name() const override;
    ParameterType get_type() const { return type_; }
    std::string get_type_name() const { return to_string(type_); }
    std::string value_to_string() const;
    ParameterValue get_parameter_value() const;

    bool as_bool() const;
    int64_t as_int() const;
    int64_t as_int64() const { return as_int(); }
    double as_double() const;
    std::string as_string() const override;
    std::vector<bool> as_bool_array() const;
    // As rclcpp: integer arrays are int64_t. as_int32_array() narrows to int.
    std::vector<int64_t> as_integer_array() const;
    std::vector<int64_t> as_int64_array() const { return as_integer_array(); }
    std::vector<int> as_int32_array() const;
    std::vector<double> as_double_array() const;
    std::vector<std::string> as_string_array() const;
    std::vector<uint8_t> as_byte_array() const;

    // rclcpp::Parameter::get_value<T>(): integral types read as int64_t, floating point types as
    // double, vectors of integral types as std::vector<int64_t> (std::vector<uint8_t> is a byte
    // array), vectors of floating point types as std::vector<double>.
    template <typename T>
    auto get_value() const
    {
      using V = std::decay_t<T>;
      if constexpr (std::is_same<V, bool>::value) return as_bool();
      else if constexpr (std::is_integral<V>::value) return as_int();
      else if constexpr (std::is_floating_point<V>::value) return as_double();
      else if constexpr (std::is_same<V, std::string>::value || std::is_same<V, const char *>::value) return as_string();
      else if constexpr (std::is_same<V, std::vector<bool>>::value) return as_bool_array();
      else if constexpr (std::is_same<V, std::vector<uint8_t>>::value) return as_byte_array();
      else if constexpr (std::is_same<V, std::vector<std::string>>::value) return as_string_array();
      else if constexpr (is_vector<V>::value && std::is_integral<typename vector_value<V>::type>::value) return as_integer_array();
      else if constexpr (is_vector<V>::value && std::is_floating_point<typename vector_value<V>::type>::value) return as_double_array();
      else if constexpr (std::is_same<V, Parameter>::value) return *this;
      else
      {
        static_assert(std::is_same<V, bool>::value, "Unsupported parameter type");
        return false;
      }
    }

    // The value converted to T (used by Node::get_parameter(name, T &) and declare_parameter<T>).
    template <typename T>
    T get_value_as() const
    {
      using V = std::decay_t<T>;
      if constexpr (is_vector<V>::value && !std::is_same<V, std::vector<bool>>::value &&
                    !std::is_same<V, std::vector<uint8_t>>::value &&
                    !std::is_same<V, std::vector<std::string>>::value)
      {
        const auto values = get_value<V>();
        return V(values.begin(), values.end());
      }
      else
      {
        return static_cast<V>(get_value<V>());
      }
    }

    bool operator==(const Parameter &rhs) const { return name_ == rhs.name_ && type_ == rhs.type_ && value_ == rhs.value_; }
    bool operator!=(const Parameter &rhs) const { return !(*this == rhs); }

  private:
    friend class ParameterValue;

    template <typename T>
    struct is_vector : std::false_type
    {
    };
    template <typename T, typename A>
    struct is_vector<std::vector<T, A>> : std::true_type
    {
    };
    template <typename T>
    struct vector_value
    {
      using type = void;
    };
    template <typename T, typename A>
    struct vector_value<std::vector<T, A>>
    {
      using type = T;
    };
    template <typename T>
    static auto convert_scalar(T value)
    {
      if constexpr (std::is_floating_point<T>::value) return static_cast<double>(value);
      else return static_cast<int64_t>(value);
    }
    template <typename T>
    static auto convert_vector(const std::vector<T> &value)
    {
      if constexpr (std::is_floating_point<T>::value) return std::vector<double>(value.begin(), value.end());
      else return std::vector<int64_t>(value.begin(), value.end());
    }

    using ValueVariant = std::variant<
        std::monostate,
        bool,
        int64_t,
        double,
        std::string,
        std::vector<bool>,
        std::vector<int64_t>,
        std::vector<double>,
        std::vector<std::string>,
        std::vector<uint8_t>>;

    std::string name_;
    ValueVariant value_;
    ParameterType type_;
  };

  using Parameters = std::unordered_map<std::string, Parameter>;
  using NodeParameters = std::unordered_map<std::string, Parameters>;

  extern NodeParameters node_parameters;
  extern std::mutex node_parameters_mutex;

  std::string get_params_file_path(int argc, char *argv[]);
  void load_parameters(const std::string &file_path);

  // Apply "-p name:=value" / "--param name:=value" arguments (rcl syntax, after
  // --ros-args) as overrides for every node. Values are parsed as YAML.
  void load_parameter_arguments(int argc, char *argv[]);

  // Look up an override for a node parameter. NodeOptions::parameter_overrides()
  // wins, then the params file / command line entries for the fully qualified
  // node name, the plain node name and "/**".
  bool find_parameter_override(
      const std::vector<Parameter> &option_overrides,
      const std::string &fully_qualified_name,
      const std::string &node_name,
      const std::string &parameter_name,
      Parameter &out);

  // Parse "--ros-args ... -p name:=value ... --params-file FILE" (NodeOptions::arguments()) into
  // overrides keyed like node_parameters ("-p" values under "/**"). Throws std::invalid_argument
  // on a malformed assignment or an unreadable parameter file, as rcl does.
  void parse_parameter_arguments(const std::vector<std::string> &arguments, NodeParameters &out);

  // Read ROS_DOMAIN_ID environment variable (defaults to 0 on unset/invalid).
  int get_default_domain_id();
} // namespace lwrcl

#include "core/parameter_value.hpp"

#endif // LWRCL_PARAMETER_HPP_
