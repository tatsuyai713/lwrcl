  struct Node::ParameterInfra
  {
    NodeParameters argument_overrides;
  };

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
