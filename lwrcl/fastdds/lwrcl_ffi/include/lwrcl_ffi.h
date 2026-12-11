#ifndef LWRCL_FFI_H_
#define LWRCL_FFI_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32)
#if defined(LWRCL_FFI_EXPORTS)
#define LWRCL_FFI_API __declspec(dllexport)
#else
#define LWRCL_FFI_API __declspec(dllimport)
#endif
#else
#define LWRCL_FFI_API
#endif

typedef struct lwrcl_node_t lwrcl_node_t;
typedef struct lwrcl_qos_t lwrcl_qos_t;
typedef struct lwrcl_timer_t lwrcl_timer_t;
typedef struct lwrcl_executor_t lwrcl_executor_t;

typedef void (*lwrcl_ffi_timer_callback_t)(void *user_data);

/* Lifecycle & utilities */
LWRCL_FFI_API void lwrcl_ffi_init(void);
LWRCL_FFI_API void lwrcl_ffi_init_args(int argc, const char **argv);
LWRCL_FFI_API void lwrcl_ffi_shutdown(void);
LWRCL_FFI_API int lwrcl_ffi_ok(void);
LWRCL_FFI_API void lwrcl_ffi_sleep_ms(uint64_t ms);

LWRCL_FFI_API void lwrcl_ffi_bytes_free(uint8_t *data);
LWRCL_FFI_API void lwrcl_ffi_string_free(char *str);
LWRCL_FFI_API const char *lwrcl_ffi_last_error(void);

/* Node */
LWRCL_FFI_API lwrcl_node_t *lwrcl_ffi_node_create(const char *name, const char *ns);
LWRCL_FFI_API lwrcl_node_t *lwrcl_ffi_node_create_with_domain(
    int32_t domain_id, const char *name, const char *ns);
LWRCL_FFI_API void lwrcl_ffi_node_destroy(lwrcl_node_t *node);
LWRCL_FFI_API void lwrcl_ffi_node_shutdown(lwrcl_node_t *node);
LWRCL_FFI_API const char *lwrcl_ffi_node_get_name(lwrcl_node_t *node);
LWRCL_FFI_API const char *lwrcl_ffi_node_get_namespace(lwrcl_node_t *node);
LWRCL_FFI_API int lwrcl_ffi_node_get_fully_qualified_name(
    lwrcl_node_t *node, char **out_data, size_t *out_length);
LWRCL_FFI_API int64_t lwrcl_ffi_node_now_ns(lwrcl_node_t *node);

LWRCL_FFI_API void lwrcl_ffi_spin(lwrcl_node_t *node);
LWRCL_FFI_API void lwrcl_ffi_spin_some(lwrcl_node_t *node);
LWRCL_FFI_API int lwrcl_ffi_try_spin_some(lwrcl_node_t *node);
LWRCL_FFI_API void lwrcl_ffi_stop_spin(lwrcl_node_t *node);

/* Logging (level: 0=DEBUG, 1=INFO, 2=WARN, 3=ERROR, 4=FATAL) */
LWRCL_FFI_API void lwrcl_ffi_log(lwrcl_node_t *node, int32_t level, const char *message);

/* Parameters */
LWRCL_FFI_API int lwrcl_ffi_node_declare_parameter_bool(
    lwrcl_node_t *node, const char *name, int default_value);
LWRCL_FFI_API int64_t lwrcl_ffi_node_declare_parameter_int(
    lwrcl_node_t *node, const char *name, int64_t default_value);
LWRCL_FFI_API double lwrcl_ffi_node_declare_parameter_double(
    lwrcl_node_t *node, const char *name, double default_value);
LWRCL_FFI_API int lwrcl_ffi_node_declare_parameter_string(
    lwrcl_node_t *node, const char *name, const char *default_value,
    char **out_data, size_t *out_length);

LWRCL_FFI_API int lwrcl_ffi_node_get_parameter_bool(
    lwrcl_node_t *node, const char *name, int *out_value);
LWRCL_FFI_API int lwrcl_ffi_node_get_parameter_int(
    lwrcl_node_t *node, const char *name, int64_t *out_value);
LWRCL_FFI_API int lwrcl_ffi_node_get_parameter_double(
    lwrcl_node_t *node, const char *name, double *out_value);
LWRCL_FFI_API int lwrcl_ffi_node_get_parameter_string(
    lwrcl_node_t *node, const char *name, char **out_data, size_t *out_length);

LWRCL_FFI_API int lwrcl_ffi_node_set_parameter_bool(
    lwrcl_node_t *node, const char *name, int value);
LWRCL_FFI_API int lwrcl_ffi_node_set_parameter_int(
    lwrcl_node_t *node, const char *name, int64_t value);
LWRCL_FFI_API int lwrcl_ffi_node_set_parameter_double(
    lwrcl_node_t *node, const char *name, double value);
LWRCL_FFI_API int lwrcl_ffi_node_set_parameter_string(
    lwrcl_node_t *node, const char *name, const char *value);

LWRCL_FFI_API int lwrcl_ffi_node_has_parameter(lwrcl_node_t *node, const char *name);
LWRCL_FFI_API int lwrcl_ffi_node_undeclare_parameter(lwrcl_node_t *node, const char *name);

/* QoS */
LWRCL_FFI_API lwrcl_qos_t *lwrcl_ffi_qos_create(uint32_t depth);
LWRCL_FFI_API lwrcl_qos_t *lwrcl_ffi_qos_create_default(void);
LWRCL_FFI_API lwrcl_qos_t *lwrcl_ffi_qos_create_sensor_data(void);
LWRCL_FFI_API lwrcl_qos_t *lwrcl_ffi_qos_create_services_default(void);
LWRCL_FFI_API lwrcl_qos_t *lwrcl_ffi_qos_create_parameters(void);
LWRCL_FFI_API lwrcl_qos_t *lwrcl_ffi_qos_create_parameter_events(void);
LWRCL_FFI_API void lwrcl_ffi_qos_destroy(lwrcl_qos_t *qos);
LWRCL_FFI_API void lwrcl_ffi_qos_set_reliable(lwrcl_qos_t *qos);
LWRCL_FFI_API void lwrcl_ffi_qos_set_best_effort(lwrcl_qos_t *qos);
LWRCL_FFI_API void lwrcl_ffi_qos_set_volatile(lwrcl_qos_t *qos);
LWRCL_FFI_API void lwrcl_ffi_qos_set_transient_local(lwrcl_qos_t *qos);
LWRCL_FFI_API void lwrcl_ffi_qos_set_keep_last(lwrcl_qos_t *qos, uint32_t depth);
LWRCL_FFI_API void lwrcl_ffi_qos_set_keep_all(lwrcl_qos_t *qos);
LWRCL_FFI_API void lwrcl_ffi_qos_set_deadline_ns(lwrcl_qos_t *qos, int64_t ns);
LWRCL_FFI_API void lwrcl_ffi_qos_set_lifespan_ns(lwrcl_qos_t *qos, int64_t ns);

/* Timers */
LWRCL_FFI_API lwrcl_timer_t *lwrcl_ffi_timer_create(
    lwrcl_node_t *node, int64_t period_ns,
    lwrcl_ffi_timer_callback_t callback, void *user_data);
LWRCL_FFI_API lwrcl_timer_t *lwrcl_ffi_wall_timer_create(
    lwrcl_node_t *node, int64_t period_ns,
    lwrcl_ffi_timer_callback_t callback, void *user_data);
LWRCL_FFI_API void lwrcl_ffi_timer_destroy(lwrcl_timer_t *timer);
LWRCL_FFI_API void lwrcl_ffi_timer_cancel(lwrcl_timer_t *timer);
LWRCL_FFI_API void lwrcl_ffi_timer_reset(lwrcl_timer_t *timer);
LWRCL_FFI_API int lwrcl_ffi_timer_is_canceled(lwrcl_timer_t *timer);
LWRCL_FFI_API int lwrcl_ffi_timer_is_ready(lwrcl_timer_t *timer);

/* Executors */
LWRCL_FFI_API lwrcl_executor_t *lwrcl_ffi_executor_single_threaded_create(void);
LWRCL_FFI_API lwrcl_executor_t *lwrcl_ffi_executor_multi_threaded_create(void);
LWRCL_FFI_API void lwrcl_ffi_executor_destroy(lwrcl_executor_t *executor);
LWRCL_FFI_API int lwrcl_ffi_executor_add_node(lwrcl_executor_t *executor, lwrcl_node_t *node);
LWRCL_FFI_API int lwrcl_ffi_executor_remove_node(lwrcl_executor_t *executor, lwrcl_node_t *node);
LWRCL_FFI_API void lwrcl_ffi_executor_spin(lwrcl_executor_t *executor);
LWRCL_FFI_API void lwrcl_ffi_executor_spin_some(lwrcl_executor_t *executor);
LWRCL_FFI_API void lwrcl_ffi_executor_cancel(lwrcl_executor_t *executor);

#ifdef __cplusplus
}
#endif

#include "lwrcl_ffi_generated.h"

#endif // LWRCL_FFI_H_
