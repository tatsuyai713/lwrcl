    // ---------------------------------------------------------------------------------------------
    // Parameters (rclcpp::Node API). As rclcpp, declaring a declared parameter throws
    // ParameterAlreadyDeclaredException, and setting an undeclared parameter throws
    // ParameterNotDeclaredException unless NodeOptions::allow_undeclared_parameters(true) (then it
    // is declared, dynamically typed). Changes are published on /parameter_events and the node
    // serves <node>/{list,get,set,set_parameters_atomically,describe,get_parameter_types} (see
    // core/parameter_runtime.inc). Differences from rclcpp: a parameter declared as double also
    // accepts an integer value; a value from a parameter file or the command line need not have the
    // declared type (an integer reads as a double).
    // ---------------------------------------------------------------------------------------------
    using PreSetParametersCallbackHandle = node_interfaces::PreSetParametersCallbackHandle;
    using PreSetParametersCallbackType = PreSetParametersCallbackHandle::PreSetParametersCallbackType;
    using OnSetParametersCallbackHandle = node_interfaces::OnSetParametersCallbackHandle;
    using OnSetParametersCallbackType = OnSetParametersCallbackHandle::OnSetParametersCallbackType;
    using OnParametersSetCallbackType = OnSetParametersCallbackType;
    using PostSetParametersCallbackHandle = node_interfaces::PostSetParametersCallbackHandle;
    using PostSetParametersCallbackType = PostSetParametersCallbackHandle::PostSetParametersCallbackType;

    void set_parameters(const std::vector<std::shared_ptr<ParameterBase>> &parameters);
    std::vector<::lwrcl::SetParametersResult> set_parameters(const std::vector<Parameter> &parameters);
    ::lwrcl::SetParametersResult set_parameters_atomically(const std::vector<Parameter> &parameters);
    ::lwrcl::SetParametersResult set_parameter(const Parameter &param)
    {
      return set_parameters_atomically({param});
    }

    bool declare_parameter(const std::string &name, const bool &default_value);
    int declare_parameter(const std::string &name, const int &default_value);
    int64_t declare_parameter(const std::string &name, const int64_t &default_value);
    double declare_parameter(const std::string &name, const double &default_value);
    std::string declare_parameter(const std::string &name, const std::string &default_value);
    std::string declare_parameter(const std::string &name, const char *default_value);
    std::vector<bool> declare_parameter(const std::string &name, const std::vector<bool> &default_value);
    std::vector<int> declare_parameter(const std::string &name, const std::vector<int> &default_value);
    std::vector<int64_t> declare_parameter(const std::string &name, const std::vector<int64_t> &default_value);
    std::vector<double> declare_parameter(const std::string &name, const std::vector<double> &default_value);
    std::vector<std::string> declare_parameter(const std::string &name, const std::vector<std::string> &default_value);
    std::vector<uint8_t> declare_parameter(const std::string &name, const std::vector<uint8_t> &default_value);

    // declare_parameter<T>(name, default[, descriptor[, ignore_override]]) as rclcpp: returns the
    // effective value as Parameter::get_value<T>() reads it (integral types as int64_t, ...).
    template <typename ParameterT>
    auto declare_parameter(
        const std::string &name, const ParameterT &default_value,
        const rcl_interfaces::msg::ParameterDescriptor &parameter_descriptor = rcl_interfaces::msg::ParameterDescriptor(),
        bool ignore_override = false)
    {
      return declare_parameter_impl(name, Parameter(name, default_value),
                                    detail::constraints_from(parameter_descriptor), ignore_override, true)
          .template get_value<ParameterT>();
    }

    // declare_parameter<T>(name): the value must come from an override (parameter file, command
    // line, NodeOptions); otherwise UninitializedStaticallyTypedParameterException, as rclcpp.
    template <typename ParameterT>
    auto declare_parameter(
        const std::string &name,
        const rcl_interfaces::msg::ParameterDescriptor &parameter_descriptor = rcl_interfaces::msg::ParameterDescriptor(),
        bool ignore_override = false)
    {
      return declare_parameter_impl(name, Parameter(name), detail::constraints_from(parameter_descriptor),
                                    ignore_override, true)
          .template get_value<ParameterT>();
    }

    // declare_parameter(name, ParameterValue[, descriptor[, ignore_override]]) as rclcpp: the
    // parameter is statically typed with the default's type unless the descriptor sets
    // dynamic_typing (a default that is not set needs dynamic_typing). Returns the effective value.
    ParameterValue declare_parameter(
        const std::string &name, const ParameterValue &default_value,
        const rcl_interfaces::msg::ParameterDescriptor &parameter_descriptor = rcl_interfaces::msg::ParameterDescriptor(),
        bool ignore_override = false)
    {
      auto constraints = detail::constraints_from(parameter_descriptor);
      if (default_value.get_type() == PARAMETER_NOT_SET && !constraints.dynamic_typing)
      {
        throw exceptions::InvalidParameterTypeException(
            name, "cannot declare a statically typed parameter with an uninitialized value");
      }
      return declare_parameter_impl(name, Parameter(name, default_value), constraints, ignore_override, false)
          .get_parameter_value();
    }

    // declare_parameter(name, type[, descriptor[, ignore_override]]) as rclcpp: the value comes from
    // an override; without one the parameter is declared unset, statically typed as `type`
    // (get<T>() on the result throws ParameterTypeException).
    // Throws std::invalid_argument for PARAMETER_NOT_SET and InvalidParameterTypeException when the
    // override has another type.
    ParameterValue declare_parameter(
        const std::string &name, ParameterType type,
        const rcl_interfaces::msg::ParameterDescriptor &parameter_descriptor = rcl_interfaces::msg::ParameterDescriptor{},
        bool ignore_override = false);

    // The parameter overrides for this node (parameter files, "-p" arguments, NodeOptions), as
    // rclcpp::node_interfaces::NodeParametersInterface::get_parameter_overrides().
    std::map<std::string, ParameterValue> get_parameter_overrides() const
    {
      std::map<std::string, ParameterValue> out;
      for (const auto &kv : collect_parameter_overrides()) out.emplace(kv.first, kv.second.get_parameter_value());
      return out;
    }

    // declare_parameters<T>(namespace, {name: default, ...}) as rclcpp ("namespace.name").
    template <typename ParameterT>
    std::vector<ParameterT> declare_parameters(
        const std::string &parameter_namespace, const std::map<std::string, ParameterT> &parameters,
        bool ignore_overrides = false)
    {
      std::vector<ParameterT> result;
      const std::string prefix = parameter_namespace.empty() ? "" : parameter_namespace + ".";
      for (const auto &kv : parameters)
      {
        result.push_back(declare_parameter_impl(prefix + kv.first, Parameter(prefix + kv.first, kv.second),
                                                detail::ParameterConstraints(), ignore_overrides, true)
                             .template get_value_as<ParameterT>());
      }
      return result;
    }

    Parameter get_parameter(const std::string &name) const;
    bool get_parameter(const std::string &name, Parameter &parameter) const;

    // get_parameter(name, value): false when the parameter is not declared. Throws
    // ParameterTypeException when the value does not convert to ParameterT.
    template <typename ParameterT>
    bool get_parameter(const std::string &name, ParameterT &value) const
    {
      Parameter parameter;
      if (!get_parameter(name, parameter) || parameter.get_type() == PARAMETER_NOT_SET) return false;
      value = parameter.template get_value_as<ParameterT>();
      return true;
    }

    template <typename ParameterT>
    bool get_parameter_or(const std::string &name, ParameterT &value, const ParameterT &alternative_value) const
    {
      if (get_parameter(name, value)) return true;
      value = alternative_value;
      return false;
    }

    template <typename ParameterT>
    ParameterT get_parameter_or(const std::string &name, const ParameterT &alternative_value) const
    {
      ParameterT value{};
      get_parameter_or(name, value, alternative_value);
      return value;
    }

    // All parameters "prefix.<name>" as {name: value}.
    template <typename ParameterT>
    bool get_parameters(const std::string &prefix, std::map<std::string, ParameterT> &values) const
    {
      const std::string with_dot = prefix.empty() ? "" : prefix + ".";
      bool found = false;
      for (const auto &name : list_parameters({}, 0).names)
      {
        if (name.compare(0, with_dot.size(), with_dot) != 0) continue;
        ParameterT value{};
        if (get_parameter(name, value))
        {
          values[name.substr(with_dot.size())] = value;
          found = true;
        }
      }
      return found;
    }

    bool has_parameter(const std::string &name) const
    {
      std::lock_guard<std::mutex> lock(parameters_mutex_);
      return parameters_.find(name) != parameters_.end();
    }
    // As rclcpp: undeclared names throw, and only dynamically typed parameters can be undeclared.
    void undeclare_parameter(const std::string &name)
    {
      std::vector<Parameter> deleted_for_event;
      undeclare_parameter_locked(name, deleted_for_event);
      publish_parameter_event({}, {}, deleted_for_event);
    }
    // rclcpp::Node::describe_parameter(s) and get_parameter_types(): undeclared names throw
    // ParameterNotDeclaredException unless undeclared parameters are allowed (then a default
    // descriptor / PARAMETER_NOT_SET).
    rcl_interfaces::msg::ParameterDescriptor describe_parameter(const std::string &name) const
    {
      return describe_parameters({name}).front();
    }
    std::vector<rcl_interfaces::msg::ParameterDescriptor> describe_parameters(const std::vector<std::string> &names) const;
    std::vector<uint8_t> get_parameter_types(const std::vector<std::string> &names) const;

  private:
    void undeclare_parameter_locked(const std::string &name, std::vector<Parameter> &deleted_for_event)
    {
      std::lock_guard<std::mutex> lock(parameters_mutex_);
      if (!parameters_.count(name)) throw exceptions::ParameterNotDeclaredException(name);
      auto constraints = parameter_constraints_.find(name);
      if (constraints == parameter_constraints_.end() || !constraints->second.dynamic_typing)
      {
        throw exceptions::InvalidParameterTypeException(name, "cannot undeclare a statically typed parameter");
      }
      Parameter deleted = parameters_[name];
      parameters_.erase(name);
      parameter_constraints_.erase(constraints);
      deleted_for_event.push_back(std::move(deleted));
    }
  public:
    std::vector<Parameter> get_parameters(const std::vector<std::string> &names) const
    {
      std::vector<Parameter> result;
      result.reserve(names.size());
      for (const auto &n : names) result.push_back(get_parameter(n));
      return result;
    }
    // As rclcpp: names under any of the prefixes (all names without prefixes), at most `depth`
    // levels ("a.b.c" is 3 levels; 0 = rcl_interfaces ListParameters DEPTH_RECURSIVE) below the
    // prefix, plus the distinct prefixes ("a.b") of the names listed.
    rcl_interfaces::msg::ListParametersResult list_parameters(
        const std::vector<std::string> &prefixes, uint64_t depth) const;

    // Parameter callbacks, as rclcpp (Jazzy). Callbacks run outside the parameter lock, the most
    // recently added first; an on-set callback that returns successful == false rejects the change.
    PreSetParametersCallbackHandle::SharedPtr add_pre_set_parameters_callback(PreSetParametersCallbackType callback)
    {
      auto handle = std::make_shared<PreSetParametersCallbackHandle>();
      handle->callback = std::move(callback);
      std::lock_guard<std::mutex> lock(parameter_callbacks_mutex_);
      pre_set_callbacks_.insert(pre_set_callbacks_.begin(), handle);
      return handle;
    }
    OnSetParametersCallbackHandle::SharedPtr add_on_set_parameters_callback(OnSetParametersCallbackType callback)
    {
      auto handle = std::make_shared<OnSetParametersCallbackHandle>();
      handle->callback = std::move(callback);
      std::lock_guard<std::mutex> lock(parameter_callbacks_mutex_);
      on_set_callbacks_.insert(on_set_callbacks_.begin(), handle);
      return handle;
    }
    PostSetParametersCallbackHandle::SharedPtr add_post_set_parameters_callback(PostSetParametersCallbackType callback)
    {
      auto handle = std::make_shared<PostSetParametersCallbackHandle>();
      handle->callback = std::move(callback);
      std::lock_guard<std::mutex> lock(parameter_callbacks_mutex_);
      post_set_callbacks_.insert(post_set_callbacks_.begin(), handle);
      return handle;
    }
    void remove_pre_set_parameters_callback(const PreSetParametersCallbackHandle *const handler)
    {
      remove_parameter_callback(pre_set_callbacks_, handler);
    }
    void remove_on_set_parameters_callback(const OnSetParametersCallbackHandle *const handler)
    {
      remove_parameter_callback(on_set_callbacks_, handler);
    }
    void remove_post_set_parameters_callback(const PostSetParametersCallbackHandle *const handler)
    {
      remove_parameter_callback(post_set_callbacks_, handler);
    }

  private:
    template <class Handles, class Handle>
    void remove_parameter_callback(Handles &handles, const Handle *handler)
    {
      std::lock_guard<std::mutex> lock(parameter_callbacks_mutex_);
      for (auto it = handles.begin(); it != handles.end(); ++it)
      {
        auto locked = it->lock();
        if (locked.get() == handler)
        {
          handles.erase(it);
          return;
        }
      }
      throw std::runtime_error("Callback doesn't exist");
    }

    template <class Handles>
    auto live_parameter_callbacks(Handles &handles)
    {
      std::vector<decltype(handles.front().lock())> live;
      std::lock_guard<std::mutex> lock(parameter_callbacks_mutex_);
      for (auto it = handles.begin(); it != handles.end();)
      {
        if (auto handle = it->lock())
        {
          live.push_back(std::move(handle));
          ++it;
        }
        else
        {
          it = handles.erase(it);
        }
      }
      return live;
    }

    Parameter declare_parameter_impl(const std::string &name, const Parameter &default_param,
                                     const detail::ParameterConstraints &constraints = detail::ParameterConstraints(),
                                     bool ignore_override = false, bool statically_typed = false);
    ::lwrcl::SetParametersResult check_parameters(const std::vector<Parameter> &parameters) const;
    ::lwrcl::SetParametersResult call_on_set_parameters_callbacks(const std::vector<Parameter> &parameters);
    void call_post_set_parameters_callbacks(const std::vector<Parameter> &parameters);

    std::mutex parameter_callbacks_mutex_;
    std::vector<PreSetParametersCallbackHandle::WeakPtr> pre_set_callbacks_;
    std::vector<OnSetParametersCallbackHandle::WeakPtr> on_set_callbacks_;
    std::vector<PostSetParametersCallbackHandle::WeakPtr> post_set_callbacks_;
    std::unordered_map<std::string, detail::ParameterConstraints> parameter_constraints_;

    // Parameter services, /parameter_events and the overrides from NodeOptions::arguments()
    // (core/parameter_runtime.inc). Created by the node constructor, released by shutdown().
    struct ParameterInfra;
    std::shared_ptr<ParameterInfra> parameter_infra_;
    void init_parameter_overrides();
    void declare_parameter_overrides();
    void start_parameter_infrastructure();
    void stop_parameter_infrastructure();
    bool find_node_parameter_override(const std::string &name, Parameter &out) const;
    std::map<std::string, Parameter> collect_parameter_overrides() const;
    void publish_parameter_event(const std::vector<Parameter> &new_parameters,
                                 const std::vector<Parameter> &changed_parameters,
                                 const std::vector<Parameter> &deleted_parameters);

  public:
