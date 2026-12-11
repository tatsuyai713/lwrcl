#ifndef LWRCL_PARAMETER_HPP_
#define LWRCL_PARAMETER_HPP_

#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <variant>
#include <vector>

namespace lwrcl
{
  class ParameterBase
  {
  public:
    virtual ~ParameterBase() = default;
    virtual const std::string &get_name() const = 0;
    virtual std::string as_string() const = 0;

  protected:
    ParameterBase() = default;
  };

  class Parameter : public ParameterBase
  {
  public:
    enum class Type
    {
      BOOL,
      INT,
      DOUBLE,
      STRING,
      BOOL_ARRAY,
      INT_ARRAY,
      DOUBLE_ARRAY,
      STRING_ARRAY,
      BYTE_ARRAY,
      UNKNOWN
    };

    Parameter();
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
    ~Parameter() override = default;

    const std::string &get_name() const override;
    Type get_type() const { return type_; }

    bool as_bool() const;
    int64_t as_int() const;
    int64_t as_int64() const { return as_int(); }
    double as_double() const;
    std::string as_string() const override;
    std::vector<bool> as_bool_array() const;
    std::vector<int> as_integer_array() const;
    std::vector<int64_t> as_int64_array() const;
    std::vector<double> as_double_array() const;
    std::vector<std::string> as_string_array() const;
    std::vector<uint8_t> as_byte_array() const;

  private:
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
    Type type_;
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

  // Read ROS_DOMAIN_ID environment variable (defaults to 0 on unset/invalid).
  int get_default_domain_id();
} // namespace lwrcl

#endif // LWRCL_PARAMETER_HPP_
