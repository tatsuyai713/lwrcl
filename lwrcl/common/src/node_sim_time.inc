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
#ifdef LWRCL_CORE_PARAMETER_TYPES_HPP_
    if (find_node_parameter_override("use_sim_time", override_param))
#else
    if (find_parameter_override(
            node_options_.parameter_overrides(), get_fully_qualified_name(), name_, "use_sim_time", override_param))
#endif
    {
      (void)detail::use_sim_time_from_parameter(override_param, use_sim_time);
    }
    {
      std::lock_guard<std::mutex> lock(parameters_mutex_);
      parameters_["use_sim_time"] = Parameter("use_sim_time", use_sim_time);
    }
#ifdef LWRCL_CORE_PARAMETER_TYPES_HPP_
    if (use_sim_time && clock_->get_clock_type() == ClockType::ROS_TIME)
#else
    if (use_sim_time)
#endif
    {
      apply_use_sim_time(true);
    }
  }

  void Node::apply_use_sim_time(bool enable)
  {
#ifdef LWRCL_NATIVE_IPC
    std::shared_ptr<void> released;
    std::lock_guard<std::mutex> lock(sim_time_mutex_);
    if (enable == bool(sim_time_source_) || closed_) return;
    if (enable)
      sim_time_source_ = std::make_shared<detail::SimTimeSource<Node>>(
          domain_, name_, get_namespace(), clock_);
    else
      released = std::move(sim_time_source_);
#else
    std::shared_ptr<void> released;
    {
      std::lock_guard<std::mutex> lock(sim_time_mutex_);
      if (enable == static_cast<bool>(sim_time_source_))
      {
        return;
      }
      if (enable)
      {
        if (closed_.load(std::memory_order_acquire))
        {
          return;
        }
#ifdef LWRCL_ZENOH_HEADER_HPP_
        if (!participant_)
        {
          get_logger().log(WARN, "use_sim_time: /clock is not received on a Native IPC graph; using system time");
          return;
        }
#endif
        try
        {
          sim_time_source_ = std::make_shared<detail::SimTimeSource<Node>>(
              get_participant(), name_, get_namespace(), clock_);
        }
        catch (const std::exception &e)
        {
          // Keep running on system time rather than failing the node.
          get_logger().log(WARN, "use_sim_time: cannot subscribe to /clock (%s); using system time", e.what());
        }
      }
      else
      {
        released = std::move(sim_time_source_);
      }
    }
    // The time source joins its thread on destruction: do it unlocked.
    released.reset();
#endif
  }

  void Node::on_parameter_set(const Parameter &param)
  {
    if (param.get_name() != "use_sim_time" || detail::is_sim_clock_node_name(name_))
    {
      return;
    }
    bool enable = false;
    if (detail::use_sim_time_from_parameter(param, enable))
    {
      apply_use_sim_time(enable);
    }
  }
