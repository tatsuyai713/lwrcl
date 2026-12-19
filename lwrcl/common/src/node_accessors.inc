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
