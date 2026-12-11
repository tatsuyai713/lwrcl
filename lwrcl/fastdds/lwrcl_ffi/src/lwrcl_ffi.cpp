#include "lwrcl_ffi.h"

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <memory>
#include <string>

#include "lwrcl.hpp"
#include "lwrcl_ffi_internal.h"

namespace
{
  thread_local std::string g_last_error;

  bool check_node(lwrcl_node_t *node, const char *func_name)
  {
    if (node == nullptr || !node->node)
    {
      lwrcl_ffi_internal::set_last_error(std::string(func_name) + ": node is null");
      return false;
    }
    return true;
  }

  bool check_qos(lwrcl_qos_t *qos, const char *func_name)
  {
    if (qos == nullptr || !qos->qos)
    {
      lwrcl_ffi_internal::set_last_error(std::string(func_name) + ": qos is null");
      return false;
    }
    return true;
  }
} // namespace

namespace lwrcl_ffi_internal
{
  void clear_last_error()
  {
    g_last_error.clear();
  }

  void set_last_error(const char *message)
  {
    if (message == nullptr)
    {
      g_last_error = "unknown error";
      return;
    }
    g_last_error = message;
  }

  void set_last_error(const std::string &message)
  {
    g_last_error = message;
  }

  int copy_string_to_out(
      const std::string &value, char **out_data, size_t *out_length, const char *func_name)
  {
    if (out_data == nullptr || out_length == nullptr)
    {
      set_last_error(std::string(func_name) + ": output pointers are null");
      return -1;
    }
    if (value.empty())
    {
      *out_data = nullptr;
      *out_length = 0;
      return 1;
    }
    auto *buffer = static_cast<char *>(std::malloc(value.size()));
    if (buffer == nullptr)
    {
      set_last_error(std::string(func_name) + ": malloc failed");
      return -1;
    }
    std::memcpy(buffer, value.data(), value.size());
    *out_data = buffer;
    *out_length = value.size();
    return 1;
  }
} // namespace lwrcl_ffi_internal

using lwrcl_ffi_internal::clear_last_error;
using lwrcl_ffi_internal::copy_string_to_out;
using lwrcl_ffi_internal::set_last_error;

extern "C" {

void lwrcl_ffi_init(void)
{
  clear_last_error();
  try
  {
    lwrcl::init(0, nullptr);
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  catch (...)
  {
    set_last_error("lwrcl_ffi_init: unknown error");
  }
}

void lwrcl_ffi_init_args(int argc, const char **argv)
{
  clear_last_error();
  try
  {
    if (argc < 0 || (argc > 0 && argv == nullptr))
    {
      set_last_error("lwrcl_ffi_init_args: invalid argc/argv");
      return;
    }
    lwrcl::init(argc, const_cast<char **>(argv));
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  catch (...)
  {
    set_last_error("lwrcl_ffi_init_args: unknown error");
  }
}

void lwrcl_ffi_shutdown(void)
{
  clear_last_error();
  try
  {
    lwrcl::shutdown();
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  catch (...)
  {
    set_last_error("lwrcl_ffi_shutdown: unknown error");
  }
}

int lwrcl_ffi_ok(void)
{
  clear_last_error();
  try
  {
    return lwrcl::ok() ? 1 : 0;
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  catch (...)
  {
    set_last_error("lwrcl_ffi_ok: unknown error");
  }
  return 0;
}

void lwrcl_ffi_sleep_ms(uint64_t ms)
{
  clear_last_error();
  try
  {
    lwrcl::sleep_for(lwrcl::Duration(std::chrono::milliseconds(ms)));
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  catch (...)
  {
    set_last_error("lwrcl_ffi_sleep_ms: unknown error");
  }
}

void lwrcl_ffi_bytes_free(uint8_t *data)
{
  clear_last_error();
  std::free(data);
}

void lwrcl_ffi_string_free(char *str)
{
  clear_last_error();
  std::free(str);
}

const char *lwrcl_ffi_last_error(void)
{
  return g_last_error.empty() ? nullptr : g_last_error.c_str();
}

/* -------------------------------------------------------------------------
 * Node
 * ------------------------------------------------------------------------- */

lwrcl_node_t *lwrcl_ffi_node_create(const char *name, const char *ns)
{
  clear_last_error();
  try
  {
    if (name == nullptr || std::strlen(name) == 0)
    {
      set_last_error("lwrcl_ffi_node_create: name is required");
      return nullptr;
    }
    auto handle = std::make_unique<lwrcl_node_t>();
    if (ns == nullptr || std::strlen(ns) == 0)
    {
      handle->node = lwrcl::Node::make_shared(std::string(name));
    }
    else
    {
      handle->node = lwrcl::Node::make_shared(std::string(name), std::string(ns));
    }
    return handle.release();
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  catch (...)
  {
    set_last_error("lwrcl_ffi_node_create: unknown error");
  }
  return nullptr;
}

lwrcl_node_t *lwrcl_ffi_node_create_with_domain(
    int32_t domain_id, const char *name, const char *ns)
{
  clear_last_error();
  try
  {
    if (name == nullptr || std::strlen(name) == 0)
    {
      set_last_error("lwrcl_ffi_node_create_with_domain: name is required");
      return nullptr;
    }
    auto handle = std::make_unique<lwrcl_node_t>();
    if (ns == nullptr || std::strlen(ns) == 0)
    {
      handle->node = lwrcl::Node::make_shared(domain_id, std::string(name));
    }
    else
    {
      handle->node = lwrcl::Node::make_shared(domain_id, std::string(name), std::string(ns));
    }
    return handle.release();
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  catch (...)
  {
    set_last_error("lwrcl_ffi_node_create_with_domain: unknown error");
  }
  return nullptr;
}

void lwrcl_ffi_node_destroy(lwrcl_node_t *node)
{
  clear_last_error();
  try
  {
    delete node;
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  catch (...)
  {
    set_last_error("lwrcl_ffi_node_destroy: unknown error");
  }
}

void lwrcl_ffi_node_shutdown(lwrcl_node_t *node)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_node_shutdown")) return;
    node->node->shutdown();
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  catch (...)
  {
    set_last_error("lwrcl_ffi_node_shutdown: unknown error");
  }
}

const char *lwrcl_ffi_node_get_name(lwrcl_node_t *node)
{
  clear_last_error();
  if (!check_node(node, "lwrcl_ffi_node_get_name")) return nullptr;
  thread_local std::string name_buf;
  name_buf = node->node->get_name();
  return name_buf.c_str();
}

const char *lwrcl_ffi_node_get_namespace(lwrcl_node_t *node)
{
  clear_last_error();
  if (!check_node(node, "lwrcl_ffi_node_get_namespace")) return nullptr;
  thread_local std::string ns_buf;
  ns_buf = node->node->get_namespace();
  return ns_buf.c_str();
}

int lwrcl_ffi_node_get_fully_qualified_name(
    lwrcl_node_t *node, char **out_data, size_t *out_length)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_node_get_fully_qualified_name")) return -1;
    return copy_string_to_out(
        node->node->get_fully_qualified_name(), out_data, out_length,
        "lwrcl_ffi_node_get_fully_qualified_name");
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  catch (...)
  {
    set_last_error("lwrcl_ffi_node_get_fully_qualified_name: unknown error");
  }
  return -1;
}

int64_t lwrcl_ffi_node_now_ns(lwrcl_node_t *node)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_node_now_ns")) return 0;
    return node->node->now().nanoseconds();
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  catch (...)
  {
    set_last_error("lwrcl_ffi_node_now_ns: unknown error");
  }
  return 0;
}

void lwrcl_ffi_spin(lwrcl_node_t *node)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_spin")) return;
    lwrcl::spin(node->node);
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  catch (...)
  {
    set_last_error("lwrcl_ffi_spin: unknown error");
  }
}

void lwrcl_ffi_spin_some(lwrcl_node_t *node)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_spin_some")) return;
    lwrcl::spin_some(node->node);
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  catch (...)
  {
    set_last_error("lwrcl_ffi_spin_some: unknown error");
  }
}

int lwrcl_ffi_try_spin_some(lwrcl_node_t *node)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_try_spin_some")) return -1;
    return node->node->try_spin_some() ? 1 : 0;
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  catch (...)
  {
    set_last_error("lwrcl_ffi_try_spin_some: unknown error");
  }
  return -1;
}

void lwrcl_ffi_stop_spin(lwrcl_node_t *node)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_stop_spin")) return;
    node->node->stop_spin();
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  catch (...)
  {
    set_last_error("lwrcl_ffi_stop_spin: unknown error");
  }
}

/* -------------------------------------------------------------------------
 * Logging
 * ------------------------------------------------------------------------- */

void lwrcl_ffi_log(lwrcl_node_t *node, int32_t level, const char *message)
{
  clear_last_error();
  try
  {
    const char *text = message ? message : "";
    lwrcl::LogLevel log_level = lwrcl::INFO;
    switch (level)
    {
    case 0: log_level = lwrcl::DEBUG; break;
    case 1: log_level = lwrcl::INFO; break;
    case 2: log_level = lwrcl::WARN; break;
    case 3: log_level = lwrcl::ERROR; break;
    case 4: log_level = lwrcl::FATAL; break;
    default: log_level = lwrcl::INFO; break;
    }
    if (node != nullptr && node->node)
    {
      node->node->get_logger().log(log_level, "%s", text);
    }
    else
    {
      lwrcl::log(log_level, "%s", text);
    }
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  catch (...)
  {
    set_last_error("lwrcl_ffi_log: unknown error");
  }
}

/* -------------------------------------------------------------------------
 * Parameters
 * ------------------------------------------------------------------------- */

int lwrcl_ffi_node_declare_parameter_bool(
    lwrcl_node_t *node, const char *name, int default_value)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_node_declare_parameter_bool")) return default_value ? 1 : 0;
    if (!name || !*name)
    {
      set_last_error("lwrcl_ffi_node_declare_parameter_bool: name is required");
      return default_value ? 1 : 0;
    }
    return node->node->declare_parameter(std::string(name), default_value != 0) ? 1 : 0;
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return default_value ? 1 : 0;
}

int64_t lwrcl_ffi_node_declare_parameter_int(
    lwrcl_node_t *node, const char *name, int64_t default_value)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_node_declare_parameter_int")) return default_value;
    if (!name || !*name)
    {
      set_last_error("lwrcl_ffi_node_declare_parameter_int: name is required");
      return default_value;
    }
    return node->node->declare_parameter(std::string(name), default_value);
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return default_value;
}

double lwrcl_ffi_node_declare_parameter_double(
    lwrcl_node_t *node, const char *name, double default_value)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_node_declare_parameter_double")) return default_value;
    if (!name || !*name)
    {
      set_last_error("lwrcl_ffi_node_declare_parameter_double: name is required");
      return default_value;
    }
    return node->node->declare_parameter(std::string(name), default_value);
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return default_value;
}

int lwrcl_ffi_node_declare_parameter_string(
    lwrcl_node_t *node, const char *name, const char *default_value,
    char **out_data, size_t *out_length)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_node_declare_parameter_string")) return -1;
    if (!name || !*name)
    {
      set_last_error("lwrcl_ffi_node_declare_parameter_string: name is required");
      return -1;
    }
    std::string val = node->node->declare_parameter(
        std::string(name), std::string(default_value ? default_value : ""));
    return copy_string_to_out(
        val, out_data, out_length, "lwrcl_ffi_node_declare_parameter_string");
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return -1;
}

int lwrcl_ffi_node_get_parameter_bool(
    lwrcl_node_t *node, const char *name, int *out_value)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_node_get_parameter_bool")) return -1;
    if (!name || !out_value)
    {
      set_last_error("lwrcl_ffi_node_get_parameter_bool: invalid arguments");
      return -1;
    }
    bool v = false;
    if (!node->node->get_parameter(std::string(name), v))
    {
      set_last_error("lwrcl_ffi_node_get_parameter_bool: parameter not found");
      return -1;
    }
    *out_value = v ? 1 : 0;
    return 0;
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return -1;
}

int lwrcl_ffi_node_get_parameter_int(
    lwrcl_node_t *node, const char *name, int64_t *out_value)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_node_get_parameter_int")) return -1;
    if (!name || !out_value)
    {
      set_last_error("lwrcl_ffi_node_get_parameter_int: invalid arguments");
      return -1;
    }
    int64_t v = 0;
    if (!node->node->get_parameter(std::string(name), v))
    {
      set_last_error("lwrcl_ffi_node_get_parameter_int: parameter not found");
      return -1;
    }
    *out_value = v;
    return 0;
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return -1;
}

int lwrcl_ffi_node_get_parameter_double(
    lwrcl_node_t *node, const char *name, double *out_value)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_node_get_parameter_double")) return -1;
    if (!name || !out_value)
    {
      set_last_error("lwrcl_ffi_node_get_parameter_double: invalid arguments");
      return -1;
    }
    double v = 0.0;
    if (!node->node->get_parameter(std::string(name), v))
    {
      set_last_error("lwrcl_ffi_node_get_parameter_double: parameter not found");
      return -1;
    }
    *out_value = v;
    return 0;
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return -1;
}

int lwrcl_ffi_node_get_parameter_string(
    lwrcl_node_t *node, const char *name, char **out_data, size_t *out_length)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_node_get_parameter_string")) return -1;
    if (!name)
    {
      set_last_error("lwrcl_ffi_node_get_parameter_string: name is null");
      return -1;
    }
    std::string v;
    if (!node->node->get_parameter(std::string(name), v))
    {
      set_last_error("lwrcl_ffi_node_get_parameter_string: parameter not found");
      return -1;
    }
    return copy_string_to_out(
        v, out_data, out_length, "lwrcl_ffi_node_get_parameter_string");
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return -1;
}

int lwrcl_ffi_node_set_parameter_bool(lwrcl_node_t *node, const char *name, int value)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_node_set_parameter_bool")) return -1;
    if (!name || !*name)
    {
      set_last_error("lwrcl_ffi_node_set_parameter_bool: name is required");
      return -1;
    }
    node->node->set_parameter(lwrcl::Parameter(std::string(name), value != 0));
    return 0;
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return -1;
}

int lwrcl_ffi_node_set_parameter_int(lwrcl_node_t *node, const char *name, int64_t value)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_node_set_parameter_int")) return -1;
    if (!name || !*name)
    {
      set_last_error("lwrcl_ffi_node_set_parameter_int: name is required");
      return -1;
    }
    node->node->set_parameter(lwrcl::Parameter(std::string(name), value));
    return 0;
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return -1;
}

int lwrcl_ffi_node_set_parameter_double(lwrcl_node_t *node, const char *name, double value)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_node_set_parameter_double")) return -1;
    if (!name || !*name)
    {
      set_last_error("lwrcl_ffi_node_set_parameter_double: name is required");
      return -1;
    }
    node->node->set_parameter(lwrcl::Parameter(std::string(name), value));
    return 0;
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return -1;
}

int lwrcl_ffi_node_set_parameter_string(
    lwrcl_node_t *node, const char *name, const char *value)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_node_set_parameter_string")) return -1;
    if (!name || !*name)
    {
      set_last_error("lwrcl_ffi_node_set_parameter_string: name is required");
      return -1;
    }
    node->node->set_parameter(
        lwrcl::Parameter(std::string(name), std::string(value ? value : "")));
    return 0;
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return -1;
}

int lwrcl_ffi_node_has_parameter(lwrcl_node_t *node, const char *name)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_node_has_parameter") || !name) return 0;
    return node->node->has_parameter(std::string(name)) ? 1 : 0;
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return 0;
}

int lwrcl_ffi_node_undeclare_parameter(lwrcl_node_t *node, const char *name)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_node_undeclare_parameter") || !name) return -1;
    node->node->undeclare_parameter(std::string(name));
    return 0;
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return -1;
}

/* -------------------------------------------------------------------------
 * QoS
 * ------------------------------------------------------------------------- */

lwrcl_qos_t *lwrcl_ffi_qos_create(uint32_t depth)
{
  clear_last_error();
  try
  {
    auto handle = std::make_unique<lwrcl_qos_t>();
    handle->qos = std::make_unique<lwrcl::QoS>(depth);
    return handle.release();
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return nullptr;
}

lwrcl_qos_t *lwrcl_ffi_qos_create_default(void)
{
  clear_last_error();
  try
  {
    auto handle = std::make_unique<lwrcl_qos_t>();
    handle->qos = std::make_unique<lwrcl::QoS>(lwrcl::KeepLast(10));
    return handle.release();
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return nullptr;
}

lwrcl_qos_t *lwrcl_ffi_qos_create_sensor_data(void)
{
  clear_last_error();
  try
  {
    auto handle = std::make_unique<lwrcl_qos_t>();
    handle->qos = std::make_unique<lwrcl::SensorDataQoS>();
    return handle.release();
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return nullptr;
}

lwrcl_qos_t *lwrcl_ffi_qos_create_services_default(void)
{
  clear_last_error();
  try
  {
    auto handle = std::make_unique<lwrcl_qos_t>();
    handle->qos = std::make_unique<lwrcl::ServicesQoS>();
    return handle.release();
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return nullptr;
}

lwrcl_qos_t *lwrcl_ffi_qos_create_parameters(void)
{
  clear_last_error();
  try
  {
    auto handle = std::make_unique<lwrcl_qos_t>();
    handle->qos = std::make_unique<lwrcl::ParametersQoS>();
    return handle.release();
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return nullptr;
}

lwrcl_qos_t *lwrcl_ffi_qos_create_parameter_events(void)
{
  clear_last_error();
  try
  {
    auto handle = std::make_unique<lwrcl_qos_t>();
    handle->qos = std::make_unique<lwrcl::ParameterEventsQoS>();
    return handle.release();
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return nullptr;
}

void lwrcl_ffi_qos_destroy(lwrcl_qos_t *qos)
{
  clear_last_error();
  delete qos;
}

void lwrcl_ffi_qos_set_reliable(lwrcl_qos_t *qos)
{
  clear_last_error();
  if (check_qos(qos, "lwrcl_ffi_qos_set_reliable")) qos->qos->reliable();
}

void lwrcl_ffi_qos_set_best_effort(lwrcl_qos_t *qos)
{
  clear_last_error();
  if (check_qos(qos, "lwrcl_ffi_qos_set_best_effort")) qos->qos->best_effort();
}

void lwrcl_ffi_qos_set_volatile(lwrcl_qos_t *qos)
{
  clear_last_error();
  if (check_qos(qos, "lwrcl_ffi_qos_set_volatile")) qos->qos->durability_volatile();
}

void lwrcl_ffi_qos_set_transient_local(lwrcl_qos_t *qos)
{
  clear_last_error();
  if (check_qos(qos, "lwrcl_ffi_qos_set_transient_local")) qos->qos->transient_local();
}

void lwrcl_ffi_qos_set_keep_last(lwrcl_qos_t *qos, uint32_t depth)
{
  clear_last_error();
  if (check_qos(qos, "lwrcl_ffi_qos_set_keep_last")) qos->qos->keep_last(depth);
}

void lwrcl_ffi_qos_set_keep_all(lwrcl_qos_t *qos)
{
  clear_last_error();
  if (check_qos(qos, "lwrcl_ffi_qos_set_keep_all")) qos->qos->keep_all();
}

void lwrcl_ffi_qos_set_deadline_ns(lwrcl_qos_t *qos, int64_t ns)
{
  clear_last_error();
  if (check_qos(qos, "lwrcl_ffi_qos_set_deadline_ns"))
  {
    qos->qos->deadline(lwrcl::Duration(ns));
  }
}

void lwrcl_ffi_qos_set_lifespan_ns(lwrcl_qos_t *qos, int64_t ns)
{
  clear_last_error();
  if (check_qos(qos, "lwrcl_ffi_qos_set_lifespan_ns"))
  {
    qos->qos->lifespan(lwrcl::Duration(ns));
  }
}

/* -------------------------------------------------------------------------
 * Timers
 * ------------------------------------------------------------------------- */

lwrcl_timer_t *lwrcl_ffi_timer_create(
    lwrcl_node_t *node, int64_t period_ns,
    lwrcl_ffi_timer_callback_t callback, void *user_data)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_timer_create")) return nullptr;
    if (callback == nullptr)
    {
      set_last_error("lwrcl_ffi_timer_create: callback is null");
      return nullptr;
    }
    auto handle = std::make_unique<lwrcl_timer_t>();
    handle->timer = node->node->create_timer(
        std::chrono::nanoseconds(period_ns),
        [callback, user_data]() { callback(user_data); });
    return handle.release();
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return nullptr;
}

lwrcl_timer_t *lwrcl_ffi_wall_timer_create(
    lwrcl_node_t *node, int64_t period_ns,
    lwrcl_ffi_timer_callback_t callback, void *user_data)
{
  clear_last_error();
  try
  {
    if (!check_node(node, "lwrcl_ffi_wall_timer_create")) return nullptr;
    if (callback == nullptr)
    {
      set_last_error("lwrcl_ffi_wall_timer_create: callback is null");
      return nullptr;
    }
    auto handle = std::make_unique<lwrcl_timer_t>();
    handle->timer = node->node->create_wall_timer(
        std::chrono::nanoseconds(period_ns),
        [callback, user_data]() { callback(user_data); });
    return handle.release();
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return nullptr;
}

void lwrcl_ffi_timer_destroy(lwrcl_timer_t *timer)
{
  clear_last_error();
  if (timer && timer->timer)
  {
    timer->timer->cancel();
  }
  delete timer;
}

void lwrcl_ffi_timer_cancel(lwrcl_timer_t *timer)
{
  clear_last_error();
  if (timer && timer->timer)
  {
    timer->timer->cancel();
  }
}

void lwrcl_ffi_timer_reset(lwrcl_timer_t *timer)
{
  clear_last_error();
  if (timer && timer->timer)
  {
    timer->timer->reset();
  }
}

int lwrcl_ffi_timer_is_canceled(lwrcl_timer_t *timer)
{
  clear_last_error();
  if (!timer || !timer->timer) return 1;
  return timer->timer->is_canceled() ? 1 : 0;
}

int lwrcl_ffi_timer_is_ready(lwrcl_timer_t *timer)
{
  clear_last_error();
  if (!timer || !timer->timer) return 0;
  return timer->timer->is_ready() ? 1 : 0;
}

/* -------------------------------------------------------------------------
 * Executors
 * ------------------------------------------------------------------------- */

lwrcl_executor_t *lwrcl_ffi_executor_single_threaded_create(void)
{
  clear_last_error();
  try
  {
    auto handle = std::make_unique<lwrcl_executor_t>();
    handle->is_multi_threaded = false;
    handle->single = std::make_unique<lwrcl::executors::SingleThreadedExecutor>();
    return handle.release();
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return nullptr;
}

lwrcl_executor_t *lwrcl_ffi_executor_multi_threaded_create(void)
{
  clear_last_error();
  try
  {
    auto handle = std::make_unique<lwrcl_executor_t>();
    handle->is_multi_threaded = true;
    handle->multi = std::make_unique<lwrcl::executors::MultiThreadedExecutor>();
    return handle.release();
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return nullptr;
}

void lwrcl_ffi_executor_destroy(lwrcl_executor_t *executor)
{
  clear_last_error();
  delete executor;
}

int lwrcl_ffi_executor_add_node(lwrcl_executor_t *executor, lwrcl_node_t *node)
{
  clear_last_error();
  try
  {
    if (!executor || !check_node(node, "lwrcl_ffi_executor_add_node")) return -1;
    if (executor->is_multi_threaded && executor->multi)
    {
      executor->multi->add_node(node->node);
    }
    else if (executor->single)
    {
      executor->single->add_node(node->node);
    }
    return 0;
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return -1;
}

int lwrcl_ffi_executor_remove_node(lwrcl_executor_t *executor, lwrcl_node_t *node)
{
  clear_last_error();
  try
  {
    if (!executor || !check_node(node, "lwrcl_ffi_executor_remove_node")) return -1;
    if (executor->is_multi_threaded && executor->multi)
    {
      executor->multi->remove_node(node->node);
    }
    else if (executor->single)
    {
      executor->single->remove_node(node->node);
    }
    return 0;
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
  return -1;
}

void lwrcl_ffi_executor_spin(lwrcl_executor_t *executor)
{
  clear_last_error();
  try
  {
    if (!executor) return;
    if (executor->is_multi_threaded && executor->multi)
    {
      executor->multi->spin();
    }
    else if (executor->single)
    {
      executor->single->spin();
    }
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
}

void lwrcl_ffi_executor_spin_some(lwrcl_executor_t *executor)
{
  clear_last_error();
  try
  {
    if (!executor) return;
    if (executor->is_multi_threaded && executor->multi)
    {
      executor->multi->spin_some();
    }
    else if (executor->single)
    {
      executor->single->spin_some();
    }
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
}

void lwrcl_ffi_executor_cancel(lwrcl_executor_t *executor)
{
  clear_last_error();
  try
  {
    if (!executor) return;
    if (executor->is_multi_threaded && executor->multi)
    {
      executor->multi->cancel();
    }
    else if (executor->single)
    {
      executor->single->cancel();
    }
  }
  catch (const std::exception &e)
  {
    set_last_error(e.what());
  }
}

} // extern "C"
