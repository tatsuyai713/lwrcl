  Parameter Node::declare_parameter_impl(const std::string &name, const Parameter &default_param,
                                        const detail::ParameterConstraints &constraints, bool ignore_override,
                                        bool statically_typed)
  {
    {
      std::lock_guard<std::mutex> lock(parameters_mutex_);
      if (parameters_.count(name)) throw exceptions::ParameterAlreadyDeclaredException(name);
    }
    Parameter chosen = default_param;
    Parameter override_param;
    if (!ignore_override && find_node_parameter_override(name, override_param))
    {
      chosen = override_param;
    }
    if (statically_typed && chosen.get_type() == PARAMETER_NOT_SET)
    {
      throw exceptions::UninitializedStaticallyTypedParameterException(name);
    }
    // As rclcpp, the on-set callbacks validate the initial value.
    auto result = call_on_set_parameters_callbacks({chosen});
    if (!detail::get_successful(result))
    {
      throw exceptions::InvalidParameterValueException(
          "parameter '" + name + "' could not be set: " + std::string(detail::get_reason(result)));
    }
    {
      std::lock_guard<std::mutex> lock(parameters_mutex_);
      if (parameters_.count(name)) throw exceptions::ParameterAlreadyDeclaredException(name);
      parameters_[name] = chosen;
      parameter_constraints_[name] = constraints;
    }
    on_parameter_set(chosen);
    call_post_set_parameters_callbacks({chosen});
    publish_parameter_event({chosen}, {}, {});
    return chosen;
  }

  ::lwrcl::SetParametersResult Node::check_parameters(const std::vector<Parameter> &parameters) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    for (const auto &p : parameters)
    {
      auto it = parameters_.find(p.get_name());
      if (it == parameters_.end()) continue;
      auto c = parameter_constraints_.find(p.get_name());
      const detail::ParameterConstraints constraints =
          c == parameter_constraints_.end() ? detail::ParameterConstraints() : c->second;
      if (constraints.read_only)
      {
        return detail::make_set_parameters_result(false, "parameter '" + p.get_name() + "' cannot be set because it is read-only");
      }
      const ParameterType declared =
          it->second.get_type() != PARAMETER_NOT_SET ? it->second.get_type() : constraints.declared_type;
      const ParameterType wanted = p.get_type();
      if (wanted == PARAMETER_NOT_SET && declared != PARAMETER_NOT_SET && !constraints.dynamic_typing)
      {
        return detail::make_set_parameters_result(false, "cannot undeclare a statically typed parameter");
      }
      const bool int_for_double = declared == PARAMETER_DOUBLE && wanted == PARAMETER_INTEGER;
      if (!constraints.dynamic_typing && declared != PARAMETER_NOT_SET && wanted != PARAMETER_NOT_SET &&
          declared != wanted && !int_for_double)
      {
        return detail::make_set_parameters_result(
            false, "Wrong parameter type, parameter {" + p.get_name() + "} is of type {" + to_string(declared) +
                       "}, setting it to {" + to_string(wanted) + "} is not allowed.");
      }
      // Ranges as rclcpp: the bounds always comply; otherwise within the bounds and on a step.
      if (constraints.has_double_range && (wanted == PARAMETER_DOUBLE || wanted == PARAMETER_INTEGER))
      {
        const double v = wanted == PARAMETER_DOUBLE ? p.as_double() : static_cast<double>(p.as_int());
        const double from = constraints.double_from, to = constraints.double_to, step = constraints.double_step;
        bool ok = v == from || v == to;
        if (!ok && v > from && v < to)
        {
          if (step == 0.0) ok = true;
          else
          {
            const double snapped = from + std::round((v - from) / step) * step;
            ok = std::abs(v - snapped) <= std::numeric_limits<double>::epsilon() * std::abs(v + snapped) * 100;
          }
        }
        if (!ok)
        {
          return detail::make_set_parameters_result(false, "Parameter {" + p.get_name() + "} doesn't comply with floating point range.");
        }
      }
      if (constraints.has_integer_range && wanted == PARAMETER_INTEGER)
      {
        const int64_t v = p.as_int();
        const int64_t from = constraints.integer_from, to = constraints.integer_to;
        const uint64_t step = constraints.integer_step;
        bool ok = v == from || v == to;
        if (!ok && v > from && v < to)
        {
          ok = step == 0 || (static_cast<uint64_t>(v - from) % step) == 0;
        }
        if (!ok)
        {
          return detail::make_set_parameters_result(false, "Parameter {" + p.get_name() + "} doesn't comply with integer range.");
        }
      }
    }
    return detail::make_set_parameters_result(true);
  }

  ::lwrcl::SetParametersResult Node::call_on_set_parameters_callbacks(const std::vector<Parameter> &parameters)
  {
    for (const auto &handle : live_parameter_callbacks(on_set_callbacks_))
    {
      if (!handle->callback) continue;
      auto result = handle->callback(parameters);
      if (!detail::get_successful(result)) return result;
    }
    return detail::make_set_parameters_result(true);
  }

  void Node::call_post_set_parameters_callbacks(const std::vector<Parameter> &parameters)
  {
    for (const auto &handle : live_parameter_callbacks(post_set_callbacks_))
    {
      if (handle->callback) handle->callback(parameters);
    }
  }

  ::lwrcl::SetParametersResult Node::set_parameters_atomically(const std::vector<Parameter> &parameters)
  {
    std::vector<Parameter> params = parameters;
    for (const auto &handle : live_parameter_callbacks(pre_set_callbacks_))
    {
      if (handle->callback) handle->callback(params);
    }
    if (params.empty())
    {
      return detail::make_set_parameters_result(
          false, "parameter list cannot be empty, this might be due to pre_set_parameters_callback modifying the original parameters list.");
    }
    // As rclcpp: an undeclared name throws unless undeclared parameters are allowed.
    if (!node_options_.allow_undeclared_parameters())
    {
      std::lock_guard<std::mutex> lock(parameters_mutex_);
      for (const auto &p : params)
      {
        if (!parameters_.count(p.get_name()))
        {
          throw exceptions::ParameterNotDeclaredException(
              "parameter '" + p.get_name() + "' cannot be set because it was not declared");
        }
      }
    }
    auto result = check_parameters(params);
    if (!detail::get_successful(result)) return result;
    result = call_on_set_parameters_callbacks(params);
    if (!detail::get_successful(result)) return result;
    std::vector<Parameter> new_parameters, changed_parameters, deleted_parameters;
    {
      std::lock_guard<std::mutex> lock(parameters_mutex_);
      for (const auto &p : params)
      {
        auto it = parameters_.find(p.get_name());
        if (p.get_type() == PARAMETER_NOT_SET)
        {
          // As rclcpp: setting a (dynamically typed) parameter to "not set" undeclares it.
          if (it != parameters_.end())
          {
            deleted_parameters.push_back(it->second);
            parameters_.erase(it);
          }
          parameter_constraints_.erase(p.get_name());
        }
        else if (it == parameters_.end())
        {
          // Implicit declaration (allow_undeclared_parameters): dynamically typed, as rclcpp.
          parameters_[p.get_name()] = p;
          detail::ParameterConstraints dynamic;
          dynamic.dynamic_typing = true;
          parameter_constraints_[p.get_name()] = dynamic;
          new_parameters.push_back(p);
        }
        else if (it->second.get_type() == PARAMETER_DOUBLE && p.get_type() == PARAMETER_INTEGER)
        {
          it->second = Parameter(p.get_name(), p.as_double());
          changed_parameters.push_back(it->second);
        }
        else
        {
          it->second = p;
          changed_parameters.push_back(p);
        }
      }
    }
    for (const auto &param : params) on_parameter_set(param);
    call_post_set_parameters_callbacks(params);
    publish_parameter_event(new_parameters, changed_parameters, deleted_parameters);
    return detail::make_set_parameters_result(true);
  }

  std::vector<::lwrcl::SetParametersResult> Node::set_parameters(const std::vector<Parameter> &parameters)
  {
    std::vector<::lwrcl::SetParametersResult> results;
    results.reserve(parameters.size());
    for (const auto &p : parameters) results.push_back(set_parameters_atomically({p}));
    return results;
  }

  void Node::set_parameters(const std::vector<std::shared_ptr<ParameterBase>> &parameters)
  {
    for (const auto &p : parameters)
    {
      if (auto typed = std::dynamic_pointer_cast<Parameter>(p)) (void)set_parameters_atomically({*typed});
    }
  }

  bool Node::declare_parameter(const std::string &name, const bool &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_bool();
  }
  int Node::declare_parameter(const std::string &name, const int &default_value)
  {
    return static_cast<int>(declare_parameter_impl(name, Parameter(name, static_cast<int64_t>(default_value))).as_int());
  }
  int64_t Node::declare_parameter(const std::string &name, const int64_t &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_int();
  }
  double Node::declare_parameter(const std::string &name, const double &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_double();
  }
  std::string Node::declare_parameter(const std::string &name, const std::string &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_string();
  }
  std::string Node::declare_parameter(const std::string &name, const char *default_value)
  {
    return declare_parameter(name, std::string(default_value ? default_value : ""));
  }
  std::vector<bool> Node::declare_parameter(const std::string &name, const std::vector<bool> &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_bool_array();
  }
  std::vector<int> Node::declare_parameter(const std::string &name, const std::vector<int> &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_int32_array();
  }
  std::vector<int64_t> Node::declare_parameter(const std::string &name, const std::vector<int64_t> &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_integer_array();
  }
  std::vector<double> Node::declare_parameter(const std::string &name, const std::vector<double> &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_double_array();
  }
  std::vector<std::string> Node::declare_parameter(const std::string &name, const std::vector<std::string> &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_string_array();
  }
  std::vector<uint8_t> Node::declare_parameter(const std::string &name, const std::vector<uint8_t> &default_value)
  {
    return declare_parameter_impl(name, Parameter(name, default_value)).as_byte_array();
  }

  Parameter Node::get_parameter(const std::string &name) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end())
    {
      // As rclcpp: with undeclared parameters allowed, an unknown name reads as "not set".
      if (node_options_.allow_undeclared_parameters()) return Parameter(name);
      throw exceptions::ParameterNotDeclaredException(name);
    }
    return it->second;
  }

  bool Node::get_parameter(const std::string &name, Parameter &parameter) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    parameter = it->second;
    return true;
  }

  void init(int argc, char *argv[])
  {
    global_stop_flag.store(false, std::memory_order_release);
    s_signal_status = 0;
    std::signal(SIGINT, lwrcl_signal_handler);
    std::signal(SIGTERM, lwrcl_signal_handler);
    const std::string params_file_path = get_params_file_path(argc, argv);
    if (!params_file_path.empty())
    {
      load_parameters(params_file_path);
    }
    load_parameter_arguments(argc, argv);
    load_log_level_arguments(argc, argv);
  }

  bool ok(void)
  {
    return !global_stop_flag.load(std::memory_order_acquire);
  }

  void shutdown(void)
  {
    global_stop_flag.store(true, std::memory_order_release);
    wake_all_active_nodes();
  }

  void stop_spin(void)
  {
    global_stop_flag.store(true, std::memory_order_release);
    wake_all_active_nodes();
  }

  void sleep_for(const lwrcl::Duration &duration)
  {
    int64_t ns = duration.nanoseconds();
    if (ns > 0) std::this_thread::sleep_for(std::chrono::nanoseconds(ns));
  }

  void spin(std::shared_ptr<lwrcl::Node> node)
  {
    if (node) node->spin();
  }

  void spin_some(std::shared_ptr<lwrcl::Node> node)
  {
    if (node) node->spin_some();
  }
