#include "local_parameters.inc"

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
