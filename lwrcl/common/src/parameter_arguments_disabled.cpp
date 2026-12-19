#include "parameter.hpp"

#include <stdexcept>

namespace lwrcl
{
  void load_parameters(const std::string &path)
  {
    if (!path.empty()) throw std::invalid_argument("Parameter files require LWRCL profile standard or higher");
  }

  void parse_parameter_arguments(const std::vector<std::string> &arguments, NodeParameters &)
  {
    bool ros_args = false;
    for (const auto &arg : arguments)
    {
      if (arg == "--ros-args") ros_args = true;
      else if (arg == "--") ros_args = false;
      else if (ros_args && (arg == "-p" || arg == "--param" || arg == "--params-file" || arg == "--param-file"))
        throw std::invalid_argument("Parameter arguments require LWRCL profile standard or higher");
    }
  }

  void load_parameter_arguments(int argc, char *argv[])
  {
    if (!argv || argc <= 1) return;
    std::vector<std::string> args;
    for (int i = 1; i < argc; ++i)
      if (argv[i]) args.emplace_back(argv[i]);
    NodeParameters unused;
    parse_parameter_arguments(args, unused);
  }
} // namespace lwrcl
