  const char *Node::get_name() const
  {
    return name_.c_str();
  }

  const char *Node::get_namespace() const
  {
    return namespace_.c_str();
  }

  const char *Node::get_fully_qualified_name() const
  {
    return fully_qualified_name_.c_str();
  }

  Logger Node::get_logger() const
  {
    return logger_;
  }

  const Node::NodeOptions &Node::get_node_options() const
  {
    return node_options_;
  }

  Clock::SharedPtr Node::get_clock() const
  {
    return clock_;
  }

  void Node::stop_spin()
  {
    stop_flag_.store(true, std::memory_order_release);
    notify_spin_wakeup();
  }

  // -------------------------------------------------------------------------
  // Simulation time (use_sim_time)
  // -------------------------------------------------------------------------
  void Node::init_sim_time()
  {
    // Re-evaluate ROS-time timers whenever simulation time moves.
    clock_->set_ros_time_update_callback([this]() { wake_for_clock_update(); });
    if (detail::is_sim_clock_node_name(name_))
    {
      return;
    }
    bool use_sim_time = false;
    Parameter override_param;
    if (find_node_parameter_override("use_sim_time", override_param))
    {
      (void)detail::use_sim_time_from_parameter(override_param, use_sim_time);
    }
    {
      std::lock_guard<std::mutex> lock(parameters_mutex_);
      parameters_["use_sim_time"] = Parameter("use_sim_time", use_sim_time);
    }
    if (use_sim_time && clock_->get_clock_type() == ClockType::ROS_TIME)
    {
      apply_use_sim_time(true);
    }
  }
