#ifndef LWRCL_FFI_INTERNAL_H_
#define LWRCL_FFI_INTERNAL_H_

#include <memory>
#include <string>

namespace lwrcl
{
  class Node;
  class QoS;
  class TimerBase;
  namespace executors
  {
    class SingleThreadedExecutor;
    class MultiThreadedExecutor;
  }
}

struct lwrcl_node_t
{
  std::shared_ptr<lwrcl::Node> node;
};

struct lwrcl_qos_t
{
  std::unique_ptr<lwrcl::QoS> qos;
};

struct lwrcl_timer_t
{
  std::shared_ptr<lwrcl::TimerBase> timer;
};

struct lwrcl_executor_t
{
  bool is_multi_threaded = false;
  std::unique_ptr<lwrcl::executors::SingleThreadedExecutor> single;
  std::unique_ptr<lwrcl::executors::MultiThreadedExecutor> multi;
};

namespace lwrcl_ffi_internal
{
  void clear_last_error();
  void set_last_error(const char *message);
  void set_last_error(const std::string &message);
  int copy_string_to_out(
      const std::string &value, char **out_data, size_t *out_length, const char *func_name);
} // namespace lwrcl_ffi_internal

#endif // LWRCL_FFI_INTERNAL_H_
