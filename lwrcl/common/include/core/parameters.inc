    void set_parameters(const std::vector<std::shared_ptr<ParameterBase>> &parameters);
    void set_parameters(const std::vector<Parameter> &parameters);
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

    template <typename T>
    T declare_parameter(const std::string &name) { return declare_parameter(name, T{}); }

    Parameter get_parameter(const std::string &name) const;
    bool get_parameter(const std::string &name, bool &bool_data) const;
    bool get_parameter(const std::string &name, int &int_data) const;
    bool get_parameter(const std::string &name, int64_t &int_data) const;
    bool get_parameter(const std::string &name, double &double_data) const;
    bool get_parameter(const std::string &name, std::string &string_data) const;
    bool get_parameter(const std::string &name, std::vector<bool> &out) const;
    bool get_parameter(const std::string &name, std::vector<int> &out) const;
    bool get_parameter(const std::string &name, std::vector<int64_t> &out) const;
    bool get_parameter(const std::string &name, std::vector<double> &out) const;
    bool get_parameter(const std::string &name, std::vector<std::string> &out) const;
    bool get_parameter(const std::string &name, std::vector<uint8_t> &out) const;

    template <typename T>
    bool get_parameter_or(const std::string &name, T &value, const T &alternative_value) const
    {
      if (get_parameter(name, value)) return true;
      value = alternative_value;
      return false;
    }

    bool has_parameter(const std::string &name) const
    {
      std::lock_guard<std::mutex> lock(parameters_mutex_);
      return parameters_.find(name) != parameters_.end();
    }
    void undeclare_parameter(const std::string &name)
    {
      std::lock_guard<std::mutex> lock(parameters_mutex_);
      parameters_.erase(name);
    }
    void set_parameter(const Parameter &param)
    {
      {
        std::lock_guard<std::mutex> lock(parameters_mutex_);
        parameters_[param.get_name()] = param;
      }
      on_parameter_set(param);
    }
    std::vector<Parameter> get_parameters(const std::vector<std::string> &names) const
    {
      std::vector<Parameter> result;
      result.reserve(names.size());
      for (const auto &n : names) result.push_back(get_parameter(n));
      return result;
    }
    std::vector<std::string> list_parameters(
        const std::vector<std::string> &prefixes, uint64_t /*depth*/) const
    {
      std::vector<std::string> result;
      std::lock_guard<std::mutex> lock(parameters_mutex_);
      for (const auto &kv : parameters_)
      {
        if (prefixes.empty())
        {
          result.push_back(kv.first);
        }
        else
        {
          for (const auto &prefix : prefixes)
          {
            if (kv.first.size() >= prefix.size() &&
                kv.first.substr(0, prefix.size()) == prefix)
            {
              result.push_back(kv.first);
              break;
            }
          }
        }
      }
      return result;
    }
