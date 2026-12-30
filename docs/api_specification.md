# LWRCL API Specification

## 1. Scope

This document specifies the public API exposed by `lwrcl` and the `rclcpp` compatibility layer in this repository.

### Zephyr API subset

The [Zenoh-Pico port](../lwrcl/zenoh-pico/README.md) supports single-threaded
publish/subscribe applications using the shared `rclcpp` compatibility headers.
Use one thread for node creation, timers, executor calls and shutdown. Check
`rclcpp::ok()` after initialization. The serialized size limit is 2,048 bytes
including the CDR header. Use KEEP_LAST and VOLATILE. Services, parameters,
simulated time, WaitSet, loaned messages and multithreaded execution are
outside the Zephyr API subset.

## 2. Namespaces

- Primary API namespace: `lwrcl`
- Compatibility namespace: `rclcpp` (mostly type aliases and wrapper functions)

## 3. Global Runtime API (`lwrcl`)

### 3.1 Lifecycle

- `void init(int argc, char *argv[])`
  - Initializes runtime and optional parameter-file loading, and applies
    `--ros-args --log-level [name:=]level`.
- `bool ok()`
  - Returns `true` while global runtime is active.
- `void shutdown()`
  - Signals global stop and deinitializes runtime.
- `void spin(std::shared_ptr<lwrcl::Node> node)`
  - Blocking callback processing loop for one node.
- `void spin_some(std::shared_ptr<lwrcl::Node> node)`
  - Non-blocking callback drain for one node.
- `void sleep_for(const lwrcl::Duration &duration)`
  - Sleeps for duration.

### 3.2 Parameter File Helpers

- `std::string get_params_file_path(int argc, char *argv[])`
- `void load_parameters(const std::string &file_path)`

### 3.3 Future Utilities

- `template <typename Duration> FutureReturnCode spin_until_future_complete(...)`
- Return codes:
  - `SUCCESS`
  - `INTERRUPTED`
  - `TIMEOUT`

## 4. Core Types

## 4.1 Node

Construction:

- `Node::make_shared(...)` overloads for:
  - domain id + optional name/namespace/options
  - existing domain participant + optional name/namespace

Getters:

- `get_participant()`
- `get_name()`, `get_namespace()`, `get_fully_qualified_name()`: `const char *`, as in rclcpp,
  valid for the life of the node (`std::string(node->get_name())` works with old and new LWRCL)
- `get_node_options()`
- `get_logger()`: named as rcl names node loggers (`/ns/node` gives `ns.node`)
- `get_clock()`, `now()`

Communication factories:

- `create_publisher<T>(topic, depth|QoS[, PublisherOptions])`
- `create_subscription<T>(topic, depth|QoS, callback[, SubscriptionOptions])`; callbacks take
  `SharedPtr`, `ConstSharedPtr`, `const T &` or `UniquePtr`, each optionally followed by
  `const MessageInfo &`
- `create_service<T>(service_name, callback[, qos, group])`; callbacks take `(request, response)`
  or `(shared_ptr<rmw_request_id_t>, request, response)`
- `create_client<T>(service_name[, qos, group])`
- `create_timer(period, callback[, group])`, `create_wall_timer(period, callback[, group, autostart])`;
  callbacks take `()` or `(TimerBase &)`
- `create_callback_group(CallbackGroupType)` (see 4.9)

<a id="graph-discovery"></a>
**Graph discovery**

Only `all` runs graph discovery. In smaller profiles node graph queries return
zero or empty collections and graph waits return immediately. Transport-level
endpoint matching remains available for normal communication.

The `all` profile provides `count_publishers(topic)`, `count_subscribers(topic)`,
`get_topic_names_and_types()` and `get_node_names()`. Node names include nodes without
topics. ROS topic names omit the DDS `rt/` prefix.

- Zenoh uses the liveliness graph, including compatible `rmw_zenoh_cpp` peers.
- Native uses the configured IPC directory, including its domain and enclave.
- On Linux and macOS, Fast DDS, Cyclone DDS, RTI DDS, vsomeip and Adaptive AUTOSAR
  use a private directory per backend and domain under `/tmp/lwrcl-graph-<uid>`.
  Set `LWRCL_GRAPH_DIR` to an absolute user-owned directory (mode 0700) to share
  metadata across containers with the same UID, or to an empty string to disable it.
  Other platforms and unavailable directories fall back to the process-local graph.

Directory discovery covers LWRCL processes using this version of the registry.
It does not enumerate arbitrary DDS participants, ROS 2 nodes or network peers.
A local publisher's matched subscriber count can also include transport peers.
Graph membership does not guarantee a QoS match or message delivery.
The registry writes node names, topic names, types and endpoint kinds on graph
changes, without message payloads, extra threads or network traffic. An advisory
file lock identifies live snapshots. A subsequent query discards snapshots left
by a crashed process. All peers must share a filesystem with working `flock`
and atomic rename support.

Parameter operations:

The following local parameter operations share one implementation on all full LWRCL backends, starting with `light`.

- `declare_parameters<T>(namespace, {name: default, ...})` (declares `namespace.name`, as rclcpp)
- `declare_parameter(name, default[, descriptor, ignore_override])` and the typed
  `declare_parameter<T>(name, default)` / `declare_parameter<T>(name)` (the latter throws
  `UninitializedStaticallyTypedParameterException` without an override); declaring twice throws
  `ParameterAlreadyDeclaredException`
- `get_parameter(name)` (throws `ParameterNotDeclaredException`), `get_parameter(name, T &)`,
  `get_parameter(name, Parameter &)`, `get_parameter_or(name, T &, default)`,
  `get_parameter_or(name, default)`, `get_parameters(...)`, `has_parameter`, `list_parameters`,
  `undeclare_parameter` (dynamically typed parameters only)
- `set_parameter`, `set_parameters`, `set_parameters_atomically` return
  `rcl_interfaces::msg::SetParametersResult`; statically typed parameters keep their type, and
  `ParameterDescriptor` `read_only`, `dynamic_typing` and the first integer/floating point range
  (without step) are enforced
- the parameter messages and services (`SetParametersResult`, `ParameterDescriptor`,
  `ParameterType`, `IntegerRange`, `FloatingPointRange`, `ListParametersResult`, `Parameter`,
  `ParameterValue`, `ParameterEvent`, `srv/ListParameters`, `DescribeParameters`, `GetParameters`,
  `GetParameterTypes`, `SetParameters`, `SetParametersAtomically`) are the generated `rcl_interfaces`
  classes of the data types package (Jazzy IDL), as in rclcpp: `rclcpp.hpp` includes them and programs
  link `rcl_interfaces` (the runtime CMake targets link it publicly). LWRCL defines no
  message type of its own; the only LWRCL-specific struct is Native's internal multiplexed parameter
  call (`core/parameter_wire.hpp`), which carries the CDR of those generated requests and responses
- `add_on_set_parameters_callback`, `add_pre_set_parameters_callback`,
  `add_post_set_parameters_callback` return handles (`node_interfaces::...CallbackHandle::SharedPtr`);
  `remove_*` with the handle

Node runtime:

- `shutdown()`
- `stop_spin()`

## 4.2 Publisher

Type: `template <typename T> class Publisher`

Key methods:

- `publish(const std::shared_ptr<T>&)`
- `publish(const T&)`
- `publish(T&)`
- `publish(LoanedMessage<T>&&)`
- `borrow_loaned_message()`
- `can_loan_messages()`
- `get_subscriber_count()`
- `get_subscription_count()` (compat alias)
- `get_topic_name()`

## 4.3 LoanedMessage

Type: `template <typename T> class LoanedMessage`

Key methods:

- `is_valid()`
- `is_loaned()`
- `get()`
- pointer/indirection operators (`->`, `*`)

## 4.4 Subscription

Type: `template <typename T> class Subscription`

Key methods:

- `get_publisher_count()`
- `stop()`
- `take(T &out_msg, MessageInfo &info)`
- `has_message()`
- `has_data()` (compat alias)
- `take_loaned_message(LoanedSubscriptionMessage<T> &out_loaned)`
- `can_loan_messages()`
- `get_message_count()`
- `get_topic_name()`

## 4.5 LoanedSubscriptionMessage

Type: `template <typename T> class LoanedSubscriptionMessage`

Key methods:

- `is_valid()`
- `get()`
- `get_sample_info()`
- `release()`
- pointer/indirection operators (`->`, `*`)

## 4.6 WaitSet

The Native and Zenoh `rclcpp::WaitSet` variants accept subscriptions, guard conditions,
timers and waitables. A guard condition, timer or waitable may be registered in only one
wait set at a time. Removing it or destroying the wait set releases the registration.
An empty wait set returns `WaitResultKind::Empty` immediately.

The polling `lwrcl::WaitSet` in Fast DDS, Cyclone DDS, RTI and Native holds weak
references to subscriptions. Keep a subscription
handle alive while waiting. A wait set with no live subscriptions returns
`WaitResultKind::Empty`. Registering the same subscription twice in one wait set or
removing an unregistered subscription throws `std::runtime_error`.

Key methods:

- `add_subscription(std::shared_ptr<Subscription<T>>)`
- `wait()`
- `wait(duration)`
- `wait_for(std::chrono::nanoseconds)`
- `remove_subscription(sub)`, `prune_deleted_entities()`
- `size_of_subscriptions()` counts registrations, including expired ones until pruned.
- `get_subscriptions()` returns a snapshot by value.

Related types:

- `WaitResult`
- `WaitResultKind` (`Ready`, `Timeout`, `Empty`, `Error`)
- `MessageInfo`

## 4.7 Service

Type: `template <typename T> class Service`

Key behavior:

- Construct with request callback
- Receives request and publishes response
- `stop()` terminates request subscription

Keep the service handle returned by a Native `rclcpp::Node` alive while serving requests.
Dropping the last handle removes its request reader. A callback already selected for
dispatch can finish. The lower-level `lwrcl::native::Node` retains its own endpoints.

## 4.8 Client

Type: `template <typename T> class Client`

Key methods:

- On Native and Zenoh, `async_send_request(request)` returns `FutureAndRequestId`.
  Call `get()` once or use `share()` to obtain a shared future. Both support
  `remove_pending_request` and `prune_pending_requests`. Native allows up to 32
  outstanding requests per client. DDS and vSomeIP return a shared future.
- Native clients and services created through the rclcpp facade use their assigned
  callback group for reply and request dispatch. Keeping a handle after the transport
  node dies does not keep the service discoverable. A pending future becomes ready with
  a broken promise when the last reply reader releases its request state.
- `async_send_request(request, callback)`; the callback gets the ready future. Native runs it on the
  node's spin thread; Zenoh runs it on the reply thread.
- `wait_for_service(timeout)`, `service_is_ready()`
- `stop()`

## 4.9 Executors

`lwrcl::executors::SingleThreadedExecutor`:

- `add_node`, `remove_node`, `spin`, `spin_some`, `cancel`, `clear`
- Both executor types accept `ExecutorOptions` and expose a typed `SharedPtr` on desktop
  backends. DDS, vSomeIP and Adaptive AUTOSAR accept the options for source compatibility
  and use the process-wide context.
- Zenoh and Native support `spin_until_future_complete(future, timeout)`,
  `spin_once(timeout)` and `spin_all(max_duration)`. A zero timeout polls once. A negative
  timeout waits indefinitely. `spin_once` runs at most one callback and rotates among
  ready nodes, subscriptions and timers. `spin_all` repeats until idle or the time budget
  expires. A zero budget allows unlimited time and a negative budget raises
  `std::invalid_argument`. Neither call interrupts a running callback.

`lwrcl::executors::MultiThreadedExecutor`:

- `add_node`, `remove_node`, `spin`, `spin_some`, `cancel`, `clear`, `get_number_of_threads()`
- Zenoh and Native support `MultiThreadedExecutor(options, threads, yield_before_execute, timeout)`.
  The thread count limits simultaneous workers across nodes. Idle waits are capped at 100 ms
  to check for shutdown and changes to the executor.

On Fast DDS, Cyclone DDS, RTI and vSomeIP, `cancel()` ends a running spin without
discarding the next one. Concurrent or recursive calls to spin the same executor throw
`std::runtime_error`. The multithreaded executor uses one worker per node by default.
An explicit smaller limit makes workers poll multiple nodes. This limit applies to
executor workers. Middleware receive threads can run independently.

Zenoh and Native support `add_callback_group` and `remove_callback_group`.
The multithreaded executor can run Reentrant callbacks concurrently. Callbacks in the
same MutuallyExclusive group run one at a time. Other backends may serialize callbacks
across the whole node.

## 4.10 Timer and Time API

`TimerBase`:

- `start()`, `stop()`, `cancel()`, `reset()`
- `is_canceled()`, `is_ready()`, `get_period()`, `time_until_trigger()`, `is_steady()`
- `get_clock()` returns `Clock::SharedPtr`

Time primitives:

- `Time(int32_t sec, uint32_t nsec, rcl_clock_type_t = RCL_SYSTEM_TIME)`,
  `Time(int64_t ns, rcl_clock_type_t = RCL_SYSTEM_TIME)`, `Time(builtin_interfaces::msg::Time,
  clock = RCL_ROS_TIME)`, `get_clock_type()`; `RCL_ROS_TIME`, `RCL_SYSTEM_TIME`, `RCL_STEADY_TIME`
- `Duration` (`from_seconds`, `from_nanoseconds`, `to_chrono`, arithmetic, conversion to and from
  `builtin_interfaces::msg::Duration`), `Clock(rcl_clock_type_t)`
- `RateBase` exposes `sleep()`, `reset()`, `get_type()` and `is_steady()`. `Rate` uses a
  system clock by default. `WallRate` derives from `Rate` and uses a steady clock.
  `GenericRate<ChronoClock>` also implements `RateBase`. Rebuild applications and libraries
  together when upgrading from the earlier class layout.

## 4.11 Parameter Types

`ParameterBase`:

- `get_name()`
- `as_string()`

`Parameter` constructors support:

- bool, any integer or floating point type, string, char*
- vectors of those, byte array

Typed conversion API (as rclcpp, a wrong type throws `ParameterTypeException`):

- `as_bool()`, `as_int()`, `as_double()`, `as_string()`
- `as_bool_array()`, `as_integer_array()` (`std::vector<int64_t>`), `as_double_array()`,
  `as_string_array()`, `as_byte_array()`; LWRCL also has `as_int32_array()`
- `get_type()` (`ParameterType`), `get_type_name()`, `get_value<T>()`, `value_to_string()`

## 4.12 QoS API

Core classes and types:

- `QoSInitialization` exposes `history_policy` and `depth`. The legacy names `history_`
  and `depth_` remain available for reading. QoS policy numbers now follow ROS 2 Jazzy.
  Rebuild all consumers and migrate persisted numeric policy values using their old symbolic names.
- `QoS`
- `RMWQoSProfile`, `RMWDuration`
- `KeepLast`, `KeepAll`. Integer queue depths use `size_t`. Fast DDS, Cyclone DDS and RTI
  reject `KeepLast` depths above `INT32_MAX` before converting to DDS history settings.

For applications that stored numeric policy values from the previous LWRCL enums,
use the old value as the column and the policy type as the row. The cell gives the new
Jazzy-compatible number. Symbolic settings need no conversion.

| Policy | Old 0 | Old 1 | Old 2 | Old 3 | Old 4 |
|---|---|---|---|---|---|
| History | 1 | 2 | 0 | 3 | Unused |
| Reliability | 2 | 1 | 0 | 4 | 3 |
| Durability | 2 | 1 | 0 | 4 | 3 |
| Liveliness | 1 | 3 | 0 | 5 | 4 |

Preset QoS classes:

- `SensorDataQoS`
- `ClockQoS` (keep last 1, best effort; used for `/clock`)
- `SystemDefaultsQoS`
- `ServicesQoS`
- `ParametersQoS`
- `ParameterEventsQoS`
- `BestEffortQoS`
- `ReliableQoS`

`QoS` fluent methods include:

- `keep_last`, `keep_all`
- `reliability`, `reliable`, `best_effort`
- `durability`, `transient_local`, `durability_volatile`
- `liveliness`, `deadline`, `lifespan`, `liveliness_lease_duration`
- `to_rmw_qos_profile()`

## 4.13 Logging

- `Logger` class with `log(level, format, ...)`, `get_name()`, `get_child(suffix)`,
  `set_level(Logger::Level)`, `get_effective_level()`
- `log(level, format, ...)` global helper
- Levels: default INFO (DEBUG hidden), changed with `LWRCL_LOG_LEVEL=debug|info|warn|error|fatal`,
  `--ros-args --log-level [name:=]level` or `Logger::set_level`; child loggers (`a.b`) inherit
- Macros:
  - `LWRCL_DEBUG/INFO/WARN/ERROR` (DDS, Zenoh, vsomeip and Adaptive AUTOSAR headers; absent with
    Native, which has only the `RCLCPP_*` macros)
  - `RCLCPP_{DEBUG,INFO,WARN,ERROR,FATAL}` with every rclcpp variant: `_ONCE`, `_EXPRESSION`,
    `_FUNCTION`, `_SKIPFIRST`, `_THROTTLE`, `_SKIPFIRST_THROTTLE` and the `_STREAM` forms
  - Arguments are not evaluated below the level. printf arguments must be trivially copyable
    (scalars, pointers and similar): a `std::string` passed to `%s` is a compile error (pass `.c_str()`)

## 5. Compatibility Layer (`rclcpp`)

`rclcpp/rclcpp.hpp` provides:

- Type aliases to `lwrcl` classes (Node, QoS, Publisher, Subscription, Client, Service, Executor,
  CallbackGroup, PublisherOptions, SubscriptionOptions, ExecutorOptions, SubscriptionBase,
  PublisherBase, ServiceBase, ClientBase, ParameterType, `exceptions`, `node_interfaces`, etc.)
- Wrapper functions:
  - `rclcpp::init`, `ok`, `spin`, `spin_some`, `shutdown`, `sleep_for`, `spin_until_future_complete`,
    `remove_ros_arguments`
- `RCLCPP_SMART_PTR_DEFINITIONS` and related macros

## 6. Error and Exception Behavior

Representative runtime errors:

- Null node pointers passed to spin functions
- Missing parameter access
- Invalid loaned message publish attempts
- Backend adapter initialization failure

Errors are primarily reported via `std::runtime_error`.

## 7. Backend-Specific Notes

- API shape is intentionally similar across backends.
- Runtime behavior can differ by backend:
  - loaning implementation path
  - QoS enforcement capabilities
  - transport-level discovery and subscription counting behavior

## 8. rclcpp Conformance

The coverage below describes the default `all` build. See the [comparison with rclcpp](../README.md#feature-support)
for the features and measured library sizes of `light`, `basic`, `standard`, `extended` and `all`.

`test/src/test_rclcpp_conformance.cpp` is one source that builds against real rclcpp (ROS 2
Jazzy) and against LWRCL. It runs in the Zenoh gtest build (`test_rclcpp_conformance`) and, for
Zenoh and Native, from the robot SDK (`sdk/tests/rclcpp_conformance/run.sh`). It covers init/ok/
shutdown, node names and logger names, a derived node with `std::bind` callbacks, every logging
macro variant and logger levels, parameters (typed declare, get/set forms, descriptors, callbacks,
exceptions), QoS (KeepLast/KeepAll, reliable/best effort, transient local, SensorDataQoS),
publishing (`const T &`, `unique_ptr`, loaned), all subscription callback forms with and without
`MessageInfo`, graph queries, timers, services and clients, Time/Duration/Clock/Rate,
Serialization, single- and multi-threaded executors and callback groups.

The per-area programs in `test/src/rclcpp_conformance/*.cpp` extend this; each one also passes
against real rclcpp Jazzy. `run.sh` additionally runs `interop_*.sh` against real ROS 2 nodes
(rmw_zenoh_cpp) on a private router.

### Backend and profile coverage

The parameter callbacks and constraints in section 4.1 work in every profile.
In `all`, Zenoh and Native start parameter services and events by default. On
DDS and SOME/IP transports select `NodeOptions().start_parameter_services(true)`
and `.start_parameter_event_publisher(true)` independently. The latter creates
a publisher on the first change. Service clients do not need either setting.

In `all` the lifecycle, component and action headers use the same
node API. Fast DDS, Cyclone DDS and vsomeip have integration tests for these
features and remote parameters between LWRCL nodes. Fast DDS pairs a reply with its request using the writer GUID and sequence
number in DDS sample metadata. A deferred callback can answer requests in any
order, including requests from different clients. A thrown callback leaves
that request unanswered. Its header is retired and later requests can complete.
Call `client->prune_pending_requests()` to abandon all outstanding Fast DDS
requests after a timeout. Their futures report a broken promise. Late replies
and replies without a matching identity are ignored. Update Fast DDS servers
before clients because older servers do not supply the related identity.

Cyclone DDS, RTI and the shared Adaptive AUTOSAR service implementation use FIFO
order without per-client wire correlation. Use one client per service on those
backends. A deferred callback must call `send_response()` for every request,
including when the application encounters an error. A missing reply blocks later
deferred responses because the transport preserves request order.
On vsomeip use separate nodes for client and server. Adaptive
AUTOSAR requires manifest entries for all endpoints. RTI DDS 7.7.0 passed individual tests for these features. The combined parameter service and event test exceeded the [evaluation license limits](../README.md#tests). The ROS 2 interop column below applies only to Zenoh.

### Zenoh and Native coverage

| Area (header) | Zenoh | Native | Interop with ROS 2 (Zenoh) | Notes |
|---|---|---|---|---|
| Context, InitOptions, contexts, `ok(ctx)`, `shutdown(ctx, reason)`, `on_shutdown`, signal handler API (`rclcpp/context.hpp`) | yes | yes | n/a | |
| `NodeOptions::context()`: a node of another context (its domain id; `--ros-args --enclave <name>` names a Native IPC graph) | yes, also on Native IPC (see below) | yes (the enclave chooses the IPC directory) | domain only | shutting such a context down does not stop its executors; a node on a Native IPC graph of a Zenoh program has publishers and subscriptions only (no services, clients, generic endpoints, parameter services or `/clock`) |
| History depth as any integer (`create_publisher<T>(topic, 10)`, `create_subscription<T>(topic, depth, cb)` with `int`, `size_t`, `long`) with every callback form | yes | yes | n/a | |
| `msg.header.stamp = node->now()` (`rclcpp::Time` to `builtin_interfaces::msg::Time`) | yes | yes | n/a | prebuilt images before `aab7ab8` lack it |
| `rmw_get_implementation_identifier()` (`rmw/rmw.h`) | `rmw_zenoh_cpp` | `rmw_lwrcl_native` | n/a | other backends `rmw_lwrcl_<backend>` |
| Lifecycle (`rclcpp_lifecycle/*`) | yes | yes | `ros2 lifecycle` | LifecyclePublisher does not convert to `rclcpp::Publisher` |
| Actions (`rclcpp_action/*`) | yes | yes | `ros2 action`, rclpy client/server | needs generated action umbrella types (data_types generator); client callbacks run on the reply thread |
| Parameter services, `/parameter_events`, Async/SyncParametersClient, ParameterEventHandler, ParameterValue, overrides, `allow_undeclared_parameters` | yes | yes (one internal multiplexed service; not ROS 2 visible) | `ros2 param` | a double parameter still accepts an integer value; the messages are the generated `rcl_interfaces` types, so the data types must include `ParameterDescriptor`, `ListParameters` and `DescribeParameters` (images built before this change lack them) |
| Node interfaces, `NodeInterfaces`, free `create_*` functions | yes | yes | n/a | time_source/waitables/type_descriptions interfaces are empty |
| Components (`rclcpp_components/*`) | static + dlopen | static + dlopen | no | ComponentManager services need composition_interfaces (not in the message set) |
| Sub-nodes, `~/` names, remapping (`-r`, `__ns`, `__node`) | yes | yes | n/a | a sub-node is listed as a separate node |
| Graph API (`get_*_names_and_types*`, `get_*_info_by_topic`, `count_*`, `wait_for_graph_change`) | yes | IPC directory | `ros2 node/topic/service` | |
| Clock jump callbacks, TimeSource, Time/Duration exceptions | yes | yes | n/a | |
| QoS builder set, profiles, `rmw_qos_profile_*`, `qos_check_compatible` | yes | yes | yes | |
| `rclcpp::exceptions::*` | yes | yes | n/a | |
| Executors: callback groups on executors, parallel Reentrant groups, real `spin_once/spin_some/spin_all` timeouts, Static/Events executor names | yes | yes | n/a | Static and Events executors are aliases of SingleThreadedExecutor |
| `rclcpp::WaitSet` family, GuardCondition | yes | yes | n/a | subscriptions polled every 1 ms; clients/services never ready |
| Client `FutureAndRequestId` and variants, `remove_pending_request`, `prune_*`, deferred service responses | yes | yes | yes | Native dispatches requests and replies in their assigned callback groups. Zenoh services ignore callback groups. |
| Generic publishers/subscriptions, SerializedMessage callbacks, `publish(SerializedMessage)` | yes | typed SerializedMessage only; generic throws | `ros2 topic echo/pub` | |
| `wait_for_message` | yes | yes | n/a | polls `take()` every 1 ms |
| QoS event callbacks, topic statistics, qos overriding options | accepted, never fire | same | n/a | |
| Not provided | | | | `create_generic_client`, `TypeAdapter`, content filters, logger/type-description services, `sleep_for(duration, context)`, `spin_*` with a base interface + future |

**One process on Zenoh and Native IPC.** A Zenoh program built with the Native transport (Linux,
CycloneDDS-generated message types: `LWRCL_HAS_NATIVE_GRAPHS`) can also join Native IPC graphs with
the rclcpp API only, the way `domain_bridge` joins two domains: a node of a context of its own whose
`init()` arguments name an enclave uses Native IPC instead of Zenoh.

```cpp
auto ipc = std::make_shared<rclcpp::Context>();
const char *args[] = {"bridge", "--ros-args", "--enclave", "/"};
ipc->init(4, args);  // InitOptions::set_domain_id(n) for another domain
auto local = std::make_shared<rclcpp::Node>("bridge_ipc", rclcpp::NodeOptions().context(ipc));
rclcpp::executors::SingleThreadedExecutor executor;  // spin it on a thread of its own
executor.add_node(local);
```

The enclave `/` is the graph the middleware configuration names (`LWRCL_NATIVE_CONFIG`, else
`LWRCL_IPC_DIR`, else `/tmp/lwrcl-<uid>`); another enclave is the base path of the graph's
directory. The directory ends in `-<domain id>`, as for a Native program. Nodes of one graph share
it. Loans (`borrow_loaned_message`) use Native shared memory. In a callback that takes the sample as
`ConstSharedPtr` or `const T &`, `publish(*msg)` on a Native publisher shares that sample instead of
copying it (a bridge forwards without an allocation).

Other differences: Native `transient_local` replays only within the process; the DDS, vsomeip
and Adaptive AUTOSAR backends keep their simpler parameter implementations and do not have the
areas above unless noted.
