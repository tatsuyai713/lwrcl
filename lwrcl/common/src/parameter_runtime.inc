  struct Node::ParameterInfra
  {
    NodeParameters argument_overrides; // from NodeOptions::arguments(), keyed like node_parameters
#if LWRCL_HAS_PARAMETER_SERVICES
    bool events = false;               // start_parameter_event_publisher
    std::mutex event_mutex;            // creates the publisher (Native: lazily) and orders events
    std::shared_ptr<Publisher<rcl_interfaces::msg::ParameterEvent>> event_publisher;
    std::shared_ptr<void> services;
#endif
  };

  void Node::init_parameter_overrides()
  {
    (void)get_fully_qualified_name(); // Populate the cached name before matching overrides.
    // A local-only node with no argument overrides needs no infrastructure.
    bool needed = !node_options_.arguments().empty();
#if LWRCL_HAS_PARAMETER_SERVICES
    needed = needed || node_options_.start_parameter_services() || node_options_.start_parameter_event_publisher();
#endif
    if (!needed) return;
    auto infra = std::make_shared<ParameterInfra>();
    if (!node_options_.arguments().empty()) parse_parameter_arguments(node_options_.arguments(), infra->argument_overrides);
    std::atomic_store(&parameter_infra_, infra);
  }

  bool Node::find_node_parameter_override(const std::string &name, Parameter &out) const
  {
    for (const auto &param : node_options_.parameter_overrides())
    {
      if (param.get_name() == name)
      {
        out = param;
        return true;
      }
    }
    if (auto infra = std::atomic_load(&parameter_infra_))
    {
      for (const std::string &key : {fully_qualified_name_, name_, std::string("/**")})
      {
        auto node_it = infra->argument_overrides.find(key);
        if (node_it == infra->argument_overrides.end()) continue;
        auto it = node_it->second.find(name);
        if (it == node_it->second.end()) continue;
        out = it->second;
        return true;
      }
    }
    return node_options_.use_global_arguments() && find_parameter_override({}, fully_qualified_name_, name_, name, out);
  }

  rcl_interfaces::msg::ListParametersResult Node::list_parameters(
      const std::vector<std::string> &prefixes, uint64_t depth) const
  {
    const char separator = '.';
    std::vector<std::string> names;
    {
      std::lock_guard<std::mutex> lock(parameters_mutex_);
      names.reserve(parameters_.size());
      for (const auto &kv : parameters_) names.push_back(kv.first);
    }
    std::sort(names.begin(), names.end()); // rclcpp keeps parameters in a std::map
    auto levels = [&](const std::string &s) { return static_cast<uint64_t>(std::count(s.begin(), s.end(), separator)); };
    rcl_interfaces::msg::ListParametersResult result;
    for (const auto &name : names)
    {
      const bool get_all = prefixes.empty() && (depth == 0 || levels(name) < depth);
      bool prefix_matches = false;
      for (const auto &prefix : prefixes)
      {
        if (name == prefix) prefix_matches = true;
        else if (name.compare(0, prefix.size() + 1, prefix + separator) == 0)
          prefix_matches = depth == 0 || levels(name.substr(prefix.size() + 1)) < depth;
        if (prefix_matches) break;
      }
      if (!get_all && !prefix_matches) continue;
      result.names.push_back(name);
      const auto last = name.find_last_of(separator);
      if (last != std::string::npos)
      {
        const std::string prefix = name.substr(0, last);
        if (std::find(result.prefixes.begin(), result.prefixes.end(), prefix) == result.prefixes.end())
          result.prefixes.push_back(prefix);
      }
    }
    return result;
  }

  std::vector<rcl_interfaces::msg::ParameterDescriptor> Node::describe_parameters(const std::vector<std::string> &names) const
  {
    std::vector<rcl_interfaces::msg::ParameterDescriptor> result;
    result.reserve(names.size());
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    for (const auto &name : names)
    {
      rcl_interfaces::msg::ParameterDescriptor d;
      d.name = name;
      auto it = parameters_.find(name);
      if (it == parameters_.end())
      {
        if (!node_options_.allow_undeclared_parameters()) throw exceptions::ParameterNotDeclaredException(name);
        result.push_back(d);
        continue;
      }
      d.type = static_cast<uint8_t>(it->second.get_type());
      auto c = parameter_constraints_.find(name);
      if (c != parameter_constraints_.end())
      {
        const auto &k = c->second;
        if (d.type == PARAMETER_NOT_SET) d.type = static_cast<uint8_t>(k.declared_type);
        d.description = k.description;
        d.additional_constraints = k.additional_constraints;
        d.read_only = k.read_only;
        d.dynamic_typing = k.dynamic_typing;
        if (k.has_double_range)
        {
          rcl_interfaces::msg::FloatingPointRange r;
          r.from_value = k.double_from;
          r.to_value = k.double_to;
          r.step = k.double_step;
          d.floating_point_range.push_back(r);
        }
        if (k.has_integer_range)
        {
          rcl_interfaces::msg::IntegerRange r;
          r.from_value = k.integer_from;
          r.to_value = k.integer_to;
          r.step = k.integer_step;
          d.integer_range.push_back(r);
        }
      }
      result.push_back(std::move(d));
    }
    return result;
  }

  std::vector<uint8_t> Node::get_parameter_types(const std::vector<std::string> &names) const
  {
    std::vector<uint8_t> result;
    result.reserve(names.size());
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    for (const auto &name : names)
    {
      auto it = parameters_.find(name);
      if (it != parameters_.end()) result.push_back(static_cast<uint8_t>(it->second.get_type()));
      else if (node_options_.allow_undeclared_parameters()) result.push_back(PARAMETER_NOT_SET);
      else throw exceptions::ParameterNotDeclaredException(name);
    }
    return result;
  }

  ParameterValue Node::declare_parameter(const std::string &name, ParameterType type,
                                        const rcl_interfaces::msg::ParameterDescriptor &parameter_descriptor,
                                        bool ignore_override)
  {
    if (type == PARAMETER_NOT_SET)
    {
      throw std::invalid_argument("declare_parameter(): the provided parameter type cannot be rclcpp::PARAMETER_NOT_SET");
    }
    auto constraints = detail::constraints_from(parameter_descriptor);
    constraints.declared_type = type;
    Parameter initial(name);
    if (!ignore_override && find_node_parameter_override(name, initial) && !constraints.dynamic_typing &&
        initial.get_type() != PARAMETER_NOT_SET && initial.get_type() != type)
    {
      // As the other declare_parameter overloads, an integer override reads as a double.
      if (type == PARAMETER_DOUBLE && initial.get_type() == PARAMETER_INTEGER)
      {
        initial = Parameter(name, static_cast<double>(initial.as_int()));
      }
      else
      {
        throw exceptions::InvalidParameterTypeException(
            name, "Wrong parameter type, parameter {" + name + "} is of type {" + to_string(type) +
                      "}, setting it to {" + to_string(initial.get_type()) + "} is not allowed.");
      }
    }
    return declare_parameter_impl(name, Parameter(name, initial.get_parameter_value()), constraints, true, false)
        .get_parameter_value();
  }

  // Every override for this node, by parameter name: the global parameter files and "-p" arguments
  // (if NodeOptions::use_global_arguments()), then NodeOptions::arguments(), then
  // NodeOptions::parameter_overrides(); within each source "/**", the node name, then the fully
  // qualified name. Later entries win.
  std::map<std::string, Parameter> Node::collect_parameter_overrides() const
  {
    std::map<std::string, Parameter> overrides;
    auto take = [&](const NodeParameters &source) {
      for (const std::string &key : {std::string("/**"), name_, fully_qualified_name_})
      {
        auto it = source.find(key);
        if (it == source.end()) continue;
        for (const auto &kv : it->second) overrides[kv.first] = kv.second;
      }
    };
    if (node_options_.use_global_arguments())
    {
      std::lock_guard<std::mutex> lock(node_parameters_mutex);
      take(node_parameters);
    }
    if (auto infra = std::atomic_load(&parameter_infra_)) take(infra->argument_overrides);
    for (const auto &p : node_options_.parameter_overrides()) overrides[p.get_name()] = p;
    return overrides;
  }

  void Node::declare_parameter_overrides()
  {
    // As rclcpp: every override for this node becomes a declared parameter.
    if (node_options_.automatically_declare_parameters_from_overrides())
    {
      for (const auto &kv : collect_parameter_overrides())
      {
        if (has_parameter(kv.first) || kv.second.get_type() == PARAMETER_NOT_SET) continue;
        declare_parameter_impl(kv.first, kv.second, detail::ParameterConstraints(), true, false);
      }
    }
  }

#if LWRCL_HAS_PARAMETER_SERVICES
#include "parameter_services.inc"
#else
  void Node::publish_parameter_event(const std::vector<Parameter> &, const std::vector<Parameter> &,
                                     const std::vector<Parameter> &) {}
  void Node::start_parameter_infrastructure()
  {
    declare_parameter_overrides();
  }
  void Node::stop_parameter_infrastructure()
  {
    std::atomic_store(&parameter_infra_, std::shared_ptr<ParameterInfra>());
  }
#endif
