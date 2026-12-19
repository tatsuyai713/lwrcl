#include "parameter.hpp"

#include <stdexcept>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cerrno>
#include <cctype>
#include <cstdio>
#include <cstdlib>

namespace lwrcl
{
  namespace
  {
    bool parse_int64(const std::string &text, int64_t &value)
    {
      if (text.empty()) return false;
      char *end = nullptr;
      errno = 0;
      long long parsed = std::strtoll(text.c_str(), &end, 10);
      if (end == text.c_str() || *end != '\0' || errno == ERANGE)
      {
        return false;
      }
      value = static_cast<int64_t>(parsed);
      return true;
    }

    bool parse_double(const std::string &text, double &value)
    {
      if (text.empty()) return false;
      char *end = nullptr;
      errno = 0;
      double parsed = std::strtod(text.c_str(), &end);
      if (end == text.c_str() || *end != '\0' || errno == ERANGE)
      {
        return false;
      }
      value = parsed;
      return true;
    }

    bool parse_bool(const std::string &text, bool &value)
    {
      std::string lower = text;
      std::transform(lower.begin(), lower.end(), lower.begin(),
                     [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
      if (lower == "true" || lower == "yes" || lower == "on")
      {
        value = true;
        return true;
      }
      if (lower == "false" || lower == "no" || lower == "off")
      {
        value = false;
        return true;
      }
      return false;
    }

    Parameter make_parameter_from_yaml_scalar(const std::string &name, const YAML::Node &node)
    {
      const std::string text = node.Scalar();
      // Preserve explicitly quoted YAML strings (e.g. "123", "true") as STRING
      if (node.Tag() == "!")
      {
        return Parameter(name, text);
      }
      int64_t int_value = 0;
      if (parse_int64(text, int_value)) return Parameter(name, int_value);
      double double_value = 0.0;
      if (parse_double(text, double_value)) return Parameter(name, double_value);
      bool bool_value = false;
      if (parse_bool(text, bool_value)) return Parameter(name, bool_value);
      return Parameter(name, text);
    }

    Parameter make_parameter_from_yaml_sequence(const std::string &name, const YAML::Node &node)
    {
      if (node.size() == 0)
      {
        return Parameter(name, std::vector<std::string>{});
      }

      bool all_bool = true;
      bool all_int = true;
      bool all_double = true;
      std::vector<bool> bools;
      std::vector<int64_t> ints;
      std::vector<double> doubles;
      std::vector<std::string> strings;

      for (const auto &elem : node)
      {
        if (!elem.IsScalar())
        {
          all_bool = all_int = all_double = false;
          YAML::Emitter em;
          em << elem;
          strings.push_back(em.c_str());
          continue;
        }
        const std::string text = elem.Scalar();
        strings.push_back(text);

        if (elem.Tag() == "!")
        {
          all_bool = all_int = all_double = false;
          continue;
        }

        bool bv = false;
        if (all_bool && parse_bool(text, bv))
        {
          bools.push_back(bv);
        }
        else
        {
          all_bool = false;
        }

        int64_t iv = 0;
        if (all_int && parse_int64(text, iv))
        {
          ints.push_back(iv);
        }
        else
        {
          all_int = false;
        }

        double dv = 0.0;
        if (all_double && parse_double(text, dv))
        {
          doubles.push_back(dv);
        }
        else
        {
          all_double = false;
        }
      }

      if (all_bool) return Parameter(name, bools);
      if (all_int) return Parameter(name, ints);
      if (all_double) return Parameter(name, doubles);
      return Parameter(name, strings);
    }

    void flatten_yaml_parameters(
        const std::string &prefix,
        const YAML::Node &node,
        Parameters &out_params)
    {
      if (!node.IsMap())
      {
        return;
      }
      for (const auto &it : node)
      {
        const std::string key = it.first.as<std::string>();
        const std::string full_key = prefix.empty() ? key : (prefix + "." + key);
        const YAML::Node &val = it.second;
        if (val.IsMap())
        {
          flatten_yaml_parameters(full_key, val, out_params);
        }
        else if (val.IsSequence())
        {
          out_params[full_key] = make_parameter_from_yaml_sequence(full_key, val);
        }
        else if (val.IsScalar())
        {
          out_params[full_key] = make_parameter_from_yaml_scalar(full_key, val);
        }
      }
    }
  } // namespace

  void load_parameters(const std::string &file_path)
  {
    if (file_path.empty()) return;
    try
    {
      YAML::Node config = YAML::LoadFile(file_path);
      if (!config.IsMap())
      {
        return;
      }
      std::lock_guard<std::mutex> lock(node_parameters_mutex);
      for (const auto &it : config)
      {
        const std::string node_key = it.first.as<std::string>();
        const YAML::Node &node_section = it.second;
        if (!node_section.IsMap()) continue;
        const YAML::Node ros_params = node_section["ros__parameters"];
        if (!ros_params || !ros_params.IsMap()) continue;

        Parameters &params = node_parameters[node_key];
        flatten_yaml_parameters("", ros_params, params);
      }
    }
    catch (const std::exception &e)
    {
      std::fprintf(stderr, "Error loading parameters from '%s': %s\n", file_path.c_str(), e.what());
    }
  }

  void load_parameter_arguments(int argc, char *argv[])
  {
    if (argv == nullptr || argc <= 1)
    {
      return;
    }
    bool in_ros_args = false;
    for (int i = 1; i < argc; ++i)
    {
      if (argv[i] == nullptr) continue;
      const std::string arg(argv[i]);
      if (arg == "--ros-args")
      {
        in_ros_args = true;
        continue;
      }
      if (arg == "--")
      {
        in_ros_args = false;
        continue;
      }
      if (!in_ros_args || (arg != "-p" && arg != "--param") || i + 1 >= argc || argv[i + 1] == nullptr)
      {
        continue;
      }
      const std::string assignment(argv[++i]);
      const auto sep = assignment.find(":=");
      if (sep == std::string::npos || sep == 0)
      {
        std::fprintf(stderr, "Ignoring malformed parameter argument '%s' (expected name:=value)\n",
                     assignment.c_str());
        continue;
      }
      const std::string name = assignment.substr(0, sep);
      const std::string value = assignment.substr(sep + 2);
      try
      {
        YAML::Node wrapper(YAML::NodeType::Map);
        wrapper[name] = YAML::Load(value);
        Parameters parsed;
        flatten_yaml_parameters("", wrapper, parsed);
        std::lock_guard<std::mutex> lock(node_parameters_mutex);
        Parameters &params = node_parameters["/**"];
        for (auto &kv : parsed)
        {
          params[kv.first] = kv.second;
        }
      }
      catch (const std::exception &e)
      {
        std::fprintf(stderr, "Ignoring parameter argument '%s': %s\n", assignment.c_str(), e.what());
      }
    }
  }

  void parse_parameter_arguments(const std::vector<std::string> &arguments, NodeParameters &out)
  {
    bool in_ros_args = false;
    for (size_t i = 0; i < arguments.size(); ++i)
    {
      const std::string &arg = arguments[i];
      if (arg == "--ros-args")
      {
        in_ros_args = true;
        continue;
      }
      if (arg == "--")
      {
        in_ros_args = false;
        continue;
      }
      if (!in_ros_args || i + 1 >= arguments.size()) continue;
      if (arg == "--params-file" || arg == "--param-file")
      {
        const std::string &file_path = arguments[++i];
        try
        {
          YAML::Node config = YAML::LoadFile(file_path);
          if (!config.IsMap()) continue;
          for (const auto &it : config)
          {
            const YAML::Node &node_section = it.second;
            if (!node_section.IsMap()) continue;
            const YAML::Node ros_params = node_section["ros__parameters"];
            if (!ros_params || !ros_params.IsMap()) continue;
            flatten_yaml_parameters("", ros_params, out[it.first.as<std::string>()]);
          }
        }
        catch (const std::exception &e)
        {
          throw std::invalid_argument("failed to load parameters from '" + file_path + "': " + e.what());
        }
      }
      else if (arg == "-p" || arg == "--param")
      {
        const std::string &assignment = arguments[++i];
        const auto sep = assignment.find(":=");
        if (sep == std::string::npos || sep == 0)
        {
          throw std::invalid_argument("malformed parameter argument '" + assignment + "' (expected name:=value)");
        }
        YAML::Node wrapper(YAML::NodeType::Map);
        wrapper[assignment.substr(0, sep)] = YAML::Load(assignment.substr(sep + 2));
        flatten_yaml_parameters("", wrapper, out["/**"]);
      }
    }
  }
} // namespace lwrcl
