// rclcpp_lifecycle conformance: LifecycleNode, State, Transition, LifecyclePublisher, the lifecycle
// state machine (callbacks returning SUCCESS/FAILURE/ERROR, exceptions, on_error), the lifecycle
// services called from an rclcpp client in the same program and the transition_event topic.
// The same source runs against real rclcpp_lifecycle (ROS 2 Jazzy) and LWRCL (Zenoh, Native).
// conformance-libs-lwrcl: -llifecycle_msgs
// conformance-libs-rclcpp: -lrclcpp_lifecycle -lrcl_lifecycle -llifecycle_msgs__rosidl_typesupport_cpp -llifecycle_msgs__rosidl_generator_c
#include <atomic>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "conformance.hpp"
#include "lifecycle_msgs/msg/transition_event.hpp"
#include "lifecycle_msgs/srv/change_state.hpp"
#include "lifecycle_msgs/srv/get_available_states.hpp"
#include "lifecycle_msgs/srv/get_available_transitions.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "rclcpp_lifecycle/transition.hpp"
#include "std_msgs/msg/int32.hpp"

using namespace std::chrono_literals;
using rclcpp_lifecycle::LifecycleNode;
using rclcpp_lifecycle::State;
using rclcpp_lifecycle::Transition;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

// lifecycle_msgs::msg::State / Transition ids.
enum : uint8_t
{
  UNKNOWN = 0,
  UNCONFIGURED = 1,
  INACTIVE = 2,
  ACTIVE = 3,
  FINALIZED = 4,
  CONFIGURING = 10,
  ERRORPROCESSING = 15,
  T_CONFIGURE = 1,
  T_CLEANUP = 2,
  T_ACTIVATE = 3,
  T_DEACTIVATE = 4,
  T_INACTIVE_SHUTDOWN = 6,
};

namespace
{
template <typename Pred>
bool spin_exec_until(rclcpp::executors::SingleThreadedExecutor &exec, Pred pred, std::chrono::milliseconds timeout = 5000ms)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline)
  {
    exec.spin_some();
    if (pred()) return true;
    std::this_thread::sleep_for(2ms);
  }
  exec.spin_some();
  return pred();
}

template <typename ServiceT>
std::shared_ptr<typename ServiceT::Response> call(rclcpp::executors::SingleThreadedExecutor &exec,
                                                  const typename rclcpp::Client<ServiceT>::SharedPtr &client,
                                                  std::shared_ptr<typename ServiceT::Request> request)
{
  std::mutex mutex;
  std::shared_ptr<typename ServiceT::Response> response;
  client->async_send_request(request, [&](typename rclcpp::Client<ServiceT>::SharedFuture f) {
    std::lock_guard<std::mutex> lock(mutex);
    response = f.get();
  });
  spin_exec_until(exec, [&]() {
    std::lock_guard<std::mutex> lock(mutex);
    return response != nullptr;
  });
  std::lock_guard<std::mutex> lock(mutex);
  return response;
}

class Managed : public LifecycleNode
{
public:
  explicit Managed(const std::string &name) : LifecycleNode(name) {}

  CallbackReturn on_configure(const State &previous_state) override
  {
    ++configured;
    configure_previous = previous_state.id();
    configure_current = get_current_state().id();
    if (throw_in_configure) throw std::runtime_error("configure failed");
    return configure_result;
  }
  CallbackReturn on_activate(const State &previous_state) override
  {
    ++activated;
    activate_previous = previous_state.id();
    return LifecycleNode::on_activate(previous_state);
  }
  CallbackReturn on_deactivate(const State &previous_state) override
  {
    ++deactivated;
    return LifecycleNode::on_deactivate(previous_state);
  }
  CallbackReturn on_cleanup(const State &) override
  {
    ++cleaned_up;
    return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_shutdown(const State &previous_state) override
  {
    shutdown_previous = previous_state.id();
    return CallbackReturn::SUCCESS;
  }
  CallbackReturn on_error(const State &previous_state) override
  {
    ++errors;
    error_previous = previous_state.id();
    return error_result;
  }

  CallbackReturn configure_result = CallbackReturn::SUCCESS;
  CallbackReturn error_result = CallbackReturn::SUCCESS;
  bool throw_in_configure = false;
  int configured = 0, activated = 0, deactivated = 0, cleaned_up = 0, errors = 0;
  int configure_previous = -1, configure_current = -1, activate_previous = -1, shutdown_previous = -1,
      error_previous = -1;
};

// An on_activate() override that does not call LifecycleNode::on_activate(): its publishers stay inactive.
class NotForwarding : public LifecycleNode
{
public:
  explicit NotForwarding(const std::string &name) : LifecycleNode(name, "/conf_lc_ns") {}
  CallbackReturn on_activate(const State &) override { return CallbackReturn::SUCCESS; }
};
} // namespace

static void test_state_and_transition()
{
  conformance::section("State and Transition");
  State unknown;
  CHECK(unknown.id() == UNKNOWN && unknown.label() == "unknown");
  State custom(ACTIVE, "foo");
  CHECK(custom.id() == ACTIVE && custom.label() == "foo");
  CHECK_THROWS(State(ACTIVE, ""), std::runtime_error);
  State copy = custom;
  CHECK(copy.id() == ACTIVE && copy.label() == "foo");

  Transition bare(T_ACTIVATE);
  CHECK(bare.id() == T_ACTIVATE && bare.label().empty());
  CHECK_THROWS(bare.start_state(), std::runtime_error);
  Transition full(T_CONFIGURE, "x", State(UNCONFIGURED, "a"), State(INACTIVE, "b"));
  CHECK(full.id() == T_CONFIGURE && full.label() == "x");
  CHECK(full.start_state().id() == UNCONFIGURED && full.goal_state().label() == "b");
  Transition copied = full;
  CHECK(copied.goal_state().id() == INACTIVE);
  CHECK(static_cast<int>(CallbackReturn::SUCCESS) == 97 && static_cast<int>(CallbackReturn::FAILURE) == 98 &&
        static_cast<int>(CallbackReturn::ERROR) == 99);
}

static void test_state_machine(const std::string &suffix)
{
  conformance::section("LifecycleNode state machine");
  auto node = std::make_shared<Managed>("conf_lc_" + suffix);
  CHECK(std::string(node->get_name()) == "conf_lc_" + suffix);
  CHECK(std::string(node->get_namespace()) == "/");
  CHECK(std::string(node->get_fully_qualified_name()) == "/conf_lc_" + suffix);
  CHECK(std::string(node->get_logger().get_name()) == "conf_lc_" + suffix);
  CHECK(node->get_current_state().id() == UNCONFIGURED);
  CHECK(node->get_current_state().label() == "unconfigured");

  const auto states = node->get_available_states();
  CHECK(states.size() == 11);
  CHECK(states.size() == 11 && states[0].id() == UNKNOWN && states[4].label() == "finalized" &&
        states[5].id() == CONFIGURING && states[10].label() == "errorprocessing");
  const auto graph = node->get_transition_graph();
  CHECK(graph.size() == 25);
  CHECK(!graph.empty() && graph[0].id() == T_CONFIGURE && graph[0].label() == "configure" &&
        graph[0].start_state().id() == UNCONFIGURED && graph[0].goal_state().id() == CONFIGURING);
  CHECK(graph.size() == 25 && graph[1].id() == 10 && graph[1].label() == "transition_success" &&
        graph[1].goal_state().id() == INACTIVE);
  CHECK(graph.size() == 25 && graph[24].id() == 62 && graph[24].start_state().id() == ERRORPROCESSING &&
        graph[24].goal_state().id() == FINALIZED);
  auto available = node->get_available_transitions();
  CHECK(available.size() == 2);
  CHECK(available.size() == 2 && available[0].id() == T_CONFIGURE && available[1].id() == 5 &&
        available[1].label() == "shutdown" && available[1].goal_state().label() == "shuttingdown");

  // LifecyclePublisher: inactive until the node is activated.
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Int32>::SharedPtr publisher =
      node->create_publisher<std_msgs::msg::Int32>("conf_lc_topic_" + suffix, 10);
  CHECK(!publisher->is_activated());
  CHECK(std::string(publisher->get_topic_name()) == "/conf_lc_topic_" + suffix);
  std::atomic<int> received{0};
  std::atomic<int> last{0};
  auto subscription = node->create_subscription<std_msgs::msg::Int32>(
      "conf_lc_topic_" + suffix, 10, [&](std_msgs::msg::Int32::ConstSharedPtr msg) {
        last = msg->data;
        ++received;
      });
  std::atomic<int> ticks{0};
  auto timer = node->create_wall_timer(5ms, [&]() { ++ticks; });
  auto spin = [&](auto pred, std::chrono::milliseconds timeout) {
    return conformance::spin_until(node->get_node_base_interface(), pred, timeout);
  };
  CHECK(spin([&]() { return ticks.load() > 0; }, 3000ms));
  CHECK(spin([&]() { return publisher->get_subscription_count() > 0; }, 3000ms));
  std_msgs::msg::Int32 msg;
  msg.data = 1;
  publisher->publish(msg);
  publisher->publish(std::make_unique<std_msgs::msg::Int32>(msg));
  spin([]() { return false; }, 300ms);
  CHECK(received == 0);

  CallbackReturn code = CallbackReturn::ERROR;
  const State &configured = node->configure(code);
  CHECK(configured.id() == INACTIVE && configured.label() == "inactive");
  CHECK(code == CallbackReturn::SUCCESS);
  CHECK(node->configured == 1 && node->configure_previous == UNCONFIGURED && node->configure_current == CONFIGURING);
  available = node->get_available_transitions();
  CHECK(available.size() == 3);

  CHECK(node->activate().id() == ACTIVE);
  CHECK(node->activated == 1 && node->activate_previous == INACTIVE);
  CHECK(publisher->is_activated());
  msg.data = 2;
  publisher->publish(msg);
  CHECK(spin([&]() { return received.load() == 1; }, 3000ms));
  CHECK(last == 2);

  CHECK(node->deactivate().id() == INACTIVE);
  CHECK(node->deactivated == 1);
  CHECK(!publisher->is_activated());
  msg.data = 3;
  publisher->publish(msg);
  spin([]() { return false; }, 300ms);
  CHECK(received == 1);

  // A transition that the current state does not have: nothing happens, the code is left as it was.
  code = CallbackReturn::FAILURE;
  CHECK(node->trigger_transition(T_CONFIGURE, code).id() == INACTIVE);
  CHECK(code == CallbackReturn::FAILURE);
  CHECK(node->configured == 1);
  CHECK(node->trigger_transition(Transition(T_ACTIVATE)).id() == ACTIVE);
  CHECK(node->trigger_transition(Transition(T_DEACTIVATE, "deactivate")).id() == INACTIVE);
  CHECK(node->cleanup().id() == UNCONFIGURED);
  CHECK(node->cleaned_up == 1);

  // FAILURE: back to the previous primary state.
  node->configure_result = CallbackReturn::FAILURE;
  CHECK(node->configure(code).id() == UNCONFIGURED);
  CHECK(code == CallbackReturn::FAILURE);
  CHECK(node->errors == 0);

  // ERROR: error processing, on_error() gets the state before the transition; SUCCESS -> unconfigured.
  node->configure_result = CallbackReturn::ERROR;
  CHECK(node->configure(code).id() == UNCONFIGURED);
  CHECK(code == CallbackReturn::ERROR);
  CHECK(node->errors == 1 && node->error_previous == UNCONFIGURED);

  // An exception in a callback is an ERROR.
  node->configure_result = CallbackReturn::SUCCESS;
  node->throw_in_configure = true;
  CHECK(node->configure(code).id() == UNCONFIGURED);
  CHECK(code == CallbackReturn::ERROR);
  CHECK(node->errors == 2);
  node->throw_in_configure = false;

  // register_on_configure() replaces on_configure().
  int registered = 0;
  CHECK(node->register_on_configure([&](const State &previous) {
    registered = previous.id() == UNCONFIGURED ? 1 : -1;
    return CallbackReturn::SUCCESS;
  }));
  CHECK(node->configure().id() == INACTIVE);
  CHECK(registered == 1);
  CHECK(node->configured == 4);
  CHECK(node->activate().id() == ACTIVE);

  // shutdown() picks the shutdown transition of the current state.
  const State &finalized = node->shutdown(code);
  CHECK(finalized.id() == FINALIZED && finalized.label() == "finalized");
  CHECK(code == CallbackReturn::SUCCESS);
  CHECK(node->shutdown_previous == ACTIVE);
  CHECK(node->get_available_transitions().empty());
  CHECK(node->shutdown().id() == FINALIZED);
  CHECK(node->configure().id() == FINALIZED);
}

static void test_error_paths(const std::string &suffix)
{
  conformance::section("Error processing with the default on_error");
  auto node = std::make_shared<LifecycleNode>("conf_lc_err_" + suffix, rclcpp::NodeOptions(), false);
  int error_calls = 0;
  CHECK(node->register_on_configure([](const State &) { return CallbackReturn::ERROR; }));
  CallbackReturn code = CallbackReturn::SUCCESS;
  // The default on_error returns SUCCESS: back to unconfigured.
  CHECK(node->configure(code).id() == UNCONFIGURED);
  CHECK(code == CallbackReturn::ERROR);

  auto other = std::make_shared<LifecycleNode>("conf_lc_err2_" + suffix, rclcpp::NodeOptions(), false);
  CHECK(other->register_on_activate([](const State &) { return CallbackReturn::FAILURE; }));
  CHECK(other->register_on_error([&](const State &) {
    ++error_calls;
    return CallbackReturn::SUCCESS;
  }));
  CHECK(other->configure().id() == INACTIVE);
  CHECK(other->activate(code).id() == INACTIVE);
  CHECK(code == CallbackReturn::FAILURE);
  CHECK(error_calls == 0);
  CHECK(other->register_on_deactivate([](const State &) -> CallbackReturn { throw std::runtime_error("x"); }));
  CHECK(other->register_on_activate([](const State &) { return CallbackReturn::SUCCESS; }));
  CHECK(other->activate().id() == ACTIVE);
  CHECK(other->deactivate(code).id() == UNCONFIGURED);
  CHECK(code == CallbackReturn::ERROR);
  CHECK(error_calls == 1);
  CHECK(other->trigger_transition(T_INACTIVE_SHUTDOWN).id() == UNCONFIGURED);
  CHECK(other->shutdown().id() == FINALIZED);

  // A registered on_activate (or an override that does not call LifecycleNode::on_activate) leaves the
  // publishers inactive, as in rclcpp.
  auto plain = std::make_shared<NotForwarding>("conf_lc_plain_" + suffix);
  CHECK(std::string(plain->get_fully_qualified_name()) == "/conf_lc_ns/conf_lc_plain_" + suffix);
  auto publisher = plain->create_publisher<std_msgs::msg::Int32>("conf_lc_plain_topic", rclcpp::QoS(5));
  CHECK(std::string(publisher->get_topic_name()) == "/conf_lc_ns/conf_lc_plain_topic");
  plain->configure();
  CHECK(plain->activate().id() == ACTIVE);
  CHECK(!publisher->is_activated());
}

static void test_parameters_and_clock(const std::string &suffix)
{
  conformance::section("LifecycleNode parameters, clock");
  auto node = std::make_shared<LifecycleNode>("conf_lc_param_" + suffix, "conf_lc_ns2");
  CHECK(std::string(node->get_namespace()) == "/conf_lc_ns2");
  CHECK(node->declare_parameter<int>("rate", 30) == 30);
  CHECK(node->declare_parameter("gain", 1.5) == 1.5);
  CHECK(node->declare_parameter("frame", std::string("base")) == "base");
  CHECK(node->has_parameter("rate"));
  CHECK(!node->has_parameter("missing"));
  CHECK(node->get_parameter("rate").as_int() == 30);
  int64_t rate = 0;
  CHECK(node->get_parameter("rate", rate) && rate == 30);
  CHECK(node->get_parameter_or("missing", 7) == 7);
  CHECK(node->set_parameter(rclcpp::Parameter("rate", 60)).successful);
  CHECK(node->get_parameter("rate").as_int() == 60);
  CHECK(node->set_parameters({rclcpp::Parameter("gain", 2.5)}).size() == 1);
  CHECK(node->get_parameters({"rate", "gain"}).size() == 2);
  CHECK(node->get_clock() != nullptr);
  CHECK(node->now().nanoseconds() > 0);
  CHECK(node->get_node_options().use_intra_process_comms() == false);
}

static void test_communication_interface(const std::string &suffix)
{
  conformance::section("Lifecycle services and transition_event");
  const std::string name = "conf_lc_srv_" + suffix;
  auto node = std::make_shared<Managed>(name);
  auto peer = std::make_shared<rclcpp::Node>("conf_lc_peer_" + suffix);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node->get_node_base_interface());
  exec.add_node(peer);

  std::mutex events_mutex;
  std::vector<lifecycle_msgs::msg::TransitionEvent> events;
  auto events_sub = peer->create_subscription<lifecycle_msgs::msg::TransitionEvent>(
      "/" + name + "/transition_event", 10,
      [&](std::shared_ptr<const lifecycle_msgs::msg::TransitionEvent> event) {
        std::lock_guard<std::mutex> lock(events_mutex);
        events.push_back(*event);
      });
  auto get_state = peer->create_client<lifecycle_msgs::srv::GetState>("/" + name + "/get_state");
  auto change_state = peer->create_client<lifecycle_msgs::srv::ChangeState>("/" + name + "/change_state");
  auto get_states = peer->create_client<lifecycle_msgs::srv::GetAvailableStates>("/" + name + "/get_available_states");
  auto get_transitions =
      peer->create_client<lifecycle_msgs::srv::GetAvailableTransitions>("/" + name + "/get_available_transitions");
  auto get_graph =
      peer->create_client<lifecycle_msgs::srv::GetAvailableTransitions>("/" + name + "/get_transition_graph");
  CHECK(get_state->wait_for_service(5s));
  CHECK(change_state->wait_for_service(5s));
  CHECK(get_states->wait_for_service(5s));
  CHECK(get_transitions->wait_for_service(5s));
  CHECK(get_graph->wait_for_service(5s));
  CHECK(spin_exec_until(exec, [&]() { return peer->count_publishers("/" + name + "/transition_event") > 0; }));
  spin_exec_until(exec, []() { return false; }, 300ms);

  auto state = call<lifecycle_msgs::srv::GetState>(exec, get_state,
                                                   std::make_shared<lifecycle_msgs::srv::GetState::Request>());
  CHECK(state && state->current_state.id == UNCONFIGURED && state->current_state.label == "unconfigured");

  auto all_states = call<lifecycle_msgs::srv::GetAvailableStates>(
      exec, get_states, std::make_shared<lifecycle_msgs::srv::GetAvailableStates::Request>());
  CHECK(all_states && all_states->available_states.size() == 11);
  CHECK(all_states && all_states->available_states.size() == 11 && all_states->available_states[3].id == ACTIVE &&
        all_states->available_states[3].label == "active");

  auto transitions = call<lifecycle_msgs::srv::GetAvailableTransitions>(
      exec, get_transitions, std::make_shared<lifecycle_msgs::srv::GetAvailableTransitions::Request>());
  CHECK(transitions && transitions->available_transitions.size() == 2);
  CHECK(transitions && transitions->available_transitions.size() == 2 &&
        transitions->available_transitions[0].transition.id == T_CONFIGURE &&
        transitions->available_transitions[0].transition.label == "configure" &&
        transitions->available_transitions[0].start_state.label == "unconfigured" &&
        transitions->available_transitions[0].goal_state.id == CONFIGURING);

  auto whole_graph = call<lifecycle_msgs::srv::GetAvailableTransitions>(
      exec, get_graph, std::make_shared<lifecycle_msgs::srv::GetAvailableTransitions::Request>());
  CHECK(whole_graph && whole_graph->available_transitions.size() == 25);

  // change_state by id.
  auto request = std::make_shared<lifecycle_msgs::srv::ChangeState::Request>();
  request->transition.id = T_CONFIGURE;
  auto changed = call<lifecycle_msgs::srv::ChangeState>(exec, change_state, request);
  CHECK(changed && changed->success);
  CHECK(node->get_current_state().id() == INACTIVE);
  CHECK(spin_exec_until(exec, [&]() {
    std::lock_guard<std::mutex> lock(events_mutex);
    return events.size() >= 2;
  }));
  {
    std::lock_guard<std::mutex> lock(events_mutex);
    CHECK(events.size() == 2);
    CHECK(events.size() >= 2 && events[0].start_state.id == UNCONFIGURED && events[0].goal_state.id == CONFIGURING &&
          events[0].goal_state.label == "configuring");
    CHECK(events.size() >= 2 && events[1].start_state.id == CONFIGURING && events[1].goal_state.id == INACTIVE &&
          events[1].goal_state.label == "inactive");
    // As rcl_lifecycle: only the states are filled in.
    CHECK(events.size() >= 2 && events[0].timestamp == 0 && events[0].transition.id == 0 &&
          events[0].transition.label.empty());
    events.clear();
  }

  // change_state by label (takes precedence over the id).
  request->transition.id = 0;
  request->transition.label = "activate";
  changed = call<lifecycle_msgs::srv::ChangeState>(exec, change_state, request);
  CHECK(changed && changed->success);
  CHECK(node->get_current_state().id() == ACTIVE);
  state = call<lifecycle_msgs::srv::GetState>(exec, get_state, std::make_shared<lifecycle_msgs::srv::GetState::Request>());
  CHECK(state && state->current_state.id == ACTIVE && state->current_state.label == "active");

  // A transition that the current state does not have, an unknown label.
  request->transition.label = "";
  request->transition.id = T_CONFIGURE;
  changed = call<lifecycle_msgs::srv::ChangeState>(exec, change_state, request);
  CHECK(changed && !changed->success);
  request->transition.label = "no_such_transition";
  changed = call<lifecycle_msgs::srv::ChangeState>(exec, change_state, request);
  CHECK(changed && !changed->success);
  CHECK(node->get_current_state().id() == ACTIVE);

  // A callback returning FAILURE: the call reports failure, the node goes back.
  request->transition.label = "deactivate";
  CHECK(call<lifecycle_msgs::srv::ChangeState>(exec, change_state, request)->success);
  request->transition.label = "cleanup";
  CHECK(call<lifecycle_msgs::srv::ChangeState>(exec, change_state, request)->success);
  node->configure_result = CallbackReturn::FAILURE;
  request->transition.label = "configure";
  changed = call<lifecycle_msgs::srv::ChangeState>(exec, change_state, request);
  CHECK(changed && !changed->success);
  CHECK(node->get_current_state().id() == UNCONFIGURED);
  CHECK(spin_exec_until(exec, [&]() {
    std::lock_guard<std::mutex> lock(events_mutex);
    return !events.empty() && events.back().goal_state.id == UNCONFIGURED && events.back().start_state.id == CONFIGURING;
  }));

  // Without the communication interface: no services.
  const std::string quiet_name = "conf_lc_quiet_" + suffix;
  auto quiet = std::make_shared<LifecycleNode>(quiet_name, rclcpp::NodeOptions(), false);
  auto quiet_client = peer->create_client<lifecycle_msgs::srv::GetState>("/" + quiet_name + "/get_state");
  CHECK(!quiet_client->wait_for_service(500ms));
  CHECK(quiet->configure().id() == INACTIVE);
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  const std::string suffix = conformance::unique_suffix();
  test_state_and_transition();
  test_state_machine(suffix);
  test_error_paths(suffix);
  test_parameters_and_clock(suffix);
  test_communication_interface(suffix);
  rclcpp::shutdown();
  return conformance::finish();
}
