#if LWRCL_HAS_SIM_TIME
#include "node_sim_time.inc"
#else
  void Node::init_sim_time()
  {
#if LWRCL_HAS_CLOCK_OVERRIDE
    clock_->set_ros_time_update_callback([this]() { wake_for_clock_update(); });
#endif
    Parameter value;
#ifdef LWRCL_CORE_PARAMETER_TYPES_HPP_
    if (find_node_parameter_override("use_sim_time", value))
#else
    if (find_parameter_override(node_options_.parameter_overrides(), get_fully_qualified_name(),
                                name_, "use_sim_time", value))
#endif
      on_parameter_set(value);
  }

  void Node::on_parameter_set(const Parameter &param)
  {
    if (param.get_name() == "use_sim_time" && param.get_type() == Parameter::Type::BOOL && param.as_bool())
      get_logger().log(WARN, "Simulation time requires LWRCL profile all");
  }
#endif
