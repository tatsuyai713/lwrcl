  Parameter Node::declare_parameter_impl(const std::string &name, const Parameter &default_param)
  {
    Parameter chosen = default_param;
    Parameter override_param;
    if (find_parameter_override(
            node_options_.parameter_overrides(), get_fully_qualified_name(), name_, name, override_param))
    {
      chosen = override_param;
    }
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it != parameters_.end()) return it->second;
    parameters_[name] = chosen;
    return chosen;
  }

  void Node::set_parameters(const std::vector<std::shared_ptr<ParameterBase>> &parameters)
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    for (const auto &p : parameters)
    {
      if (p)
      {
        if (auto typed = std::dynamic_pointer_cast<Parameter>(p))
        {
          parameters_[typed->get_name()] = *typed;
        }
      }
    }
    for (const auto &param : parameters)
    {
      if (auto typed = std::dynamic_pointer_cast<Parameter>(param)) on_parameter_set(*typed);
    }
  }

  void Node::set_parameters(const std::vector<Parameter> &parameters)
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    for (const auto &p : parameters)
    {
      parameters_[p.get_name()] = p;
    }
    for (const auto &param : parameters) on_parameter_set(param);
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
    return declare_parameter_impl(name, Parameter(name, default_value)).as_integer_array();
  }
  std::vector<int64_t> Node::declare_parameter(const std::string &name, const std::vector<int64_t> &default_value)
  {
    std::vector<int> tmp(default_value.begin(), default_value.end());
    auto res = declare_parameter_impl(name, Parameter(name, tmp)).as_integer_array();
    return std::vector<int64_t>(res.begin(), res.end());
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
      throw std::runtime_error("Parameter not declared: " + name);
    }
    return it->second;
  }

  bool Node::get_parameter(const std::string &name, bool &bool_data) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    bool_data = it->second.as_bool();
    return true;
  }
  bool Node::get_parameter(const std::string &name, int &int_data) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    int_data = static_cast<int>(it->second.as_int());
    return true;
  }
  bool Node::get_parameter(const std::string &name, int64_t &int_data) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    int_data = it->second.as_int();
    return true;
  }
  bool Node::get_parameter(const std::string &name, double &double_data) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    double_data = it->second.as_double();
    return true;
  }
  bool Node::get_parameter(const std::string &name, std::string &string_data) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    string_data = it->second.as_string();
    return true;
  }
  bool Node::get_parameter(const std::string &name, std::vector<bool> &out) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    out = it->second.as_bool_array();
    return true;
  }
  bool Node::get_parameter(const std::string &name, std::vector<int> &out) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    out = it->second.as_integer_array();
    return true;
  }
  bool Node::get_parameter(const std::string &name, std::vector<int64_t> &out) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    const auto &arr = it->second.as_integer_array();
    out.assign(arr.begin(), arr.end());
    return true;
  }
  bool Node::get_parameter(const std::string &name, std::vector<double> &out) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    out = it->second.as_double_array();
    return true;
  }
  bool Node::get_parameter(const std::string &name, std::vector<std::string> &out) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    out = it->second.as_string_array();
    return true;
  }
  bool Node::get_parameter(const std::string &name, std::vector<uint8_t> &out) const
  {
    std::lock_guard<std::mutex> lock(parameters_mutex_);
    auto it = parameters_.find(name);
    if (it == parameters_.end()) return false;
    out = it->second.as_byte_array();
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
