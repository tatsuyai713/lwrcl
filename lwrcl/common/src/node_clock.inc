  void Node::init_sim_time()
  {
    if (LWRCL_HAS_CLOCK_OVERRIDE) clock_->set_ros_time_update_callback([this]() { wake_for_clock_update(); });
    Parameter value;
    if (find_node_parameter_override("use_sim_time", value))
      on_parameter_set(value);
  }

  void Node::on_parameter_set(const Parameter &param)
  {
    if (param.get_name() == "use_sim_time" && param.get_type() == Parameter::Type::BOOL && param.as_bool())
      get_logger().log(WARN, "Simulation time requires LWRCL profile extended or higher");
  }
