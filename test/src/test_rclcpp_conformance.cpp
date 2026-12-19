/**
 * @file test_rclcpp_conformance.cpp
 * @brief rclcpp API conformance: one source for real rclcpp (ROS 2 Jazzy) and LWRCL.
 *
 * Build against real rclcpp (no LWRCL headers) to confirm that the expected results
 * are rclcpp's, and against each LWRCL backend to confirm that LWRCL matches them.
 * The program prints one line per check and returns the number of failures.
 *
 * Covered: init/ok/shutdown, node names, NodeOptions, a derived node with std::bind
 * callbacks, logging (all macro variants, Logger levels and children), parameters
 * (typed declare, get forms, set forms, callbacks, descriptors, exceptions), QoS
 * (KeepLast/KeepAll, reliable/best_effort, transient_local, SensorDataQoS), publish
 * forms (const T&, unique_ptr, loaned), subscription callback forms (SharedPtr,
 * ConstSharedPtr, const T&, UniquePtr, each with and without MessageInfo, std::bind),
 * graph queries, wall/steady timers (cancel, reset, TimerBase& callbacks), services
 * and clients (two- and three-argument callbacks, async_send_request with and without
 * a callback), Time/Duration/Clock/Rate, executors (SingleThreaded and
 * MultiThreaded, spin_some, spin_until_future_complete), callback groups and
 * Serialization/SerializedMessage.
 *
 * LWRCL differences are listed in docs/api_specification.md ("rclcpp conformance").
 * The few places where rclcpp has more than LWRCL are under CONFORMANCE_REAL_RCLCPP.
 */
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <time.h>

#include "rclcpp/rclcpp.hpp"
// rclcpp.hpp first, then the generated rcl_interfaces headers (the reverse order is compiled by
// sdk/tests/rclcpp_conformance/run.sh). With LWRCL, rcl_interfaces::msg::SetParametersResult below is
// the generated class, which converts to and from the parameter API's result.
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rcl_interfaces/srv/set_parameters.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

// Real rclcpp's include guard. LWRCL's rclcpp.hpp uses RCLCPP_HPP_.
#if defined(RCLCPP__RCLCPP_HPP_)
#define CONFORMANCE_REAL_RCLCPP 1
#endif

using namespace std::chrono_literals;
using std::placeholders::_1;
using std::placeholders::_2;

namespace
{
int g_failures = 0;
int g_checks = 0;

#define CHECK(cond)                                                                 \
  do                                                                                \
  {                                                                                 \
    ++g_checks;                                                                     \
    if (cond)                                                                       \
    {                                                                               \
      std::printf("  ok    %s\n", #cond);                                           \
    }                                                                               \
    else                                                                            \
    {                                                                               \
      ++g_failures;                                                                 \
      std::printf("  FAIL  %s  (%s:%d)\n", #cond, __FILE__, __LINE__);              \
    }                                                                               \
  } while (0)

#define CHECK_THROWS(expr, exception_type)                                          \
  do                                                                                \
  {                                                                                 \
    bool thrown = false;                                                            \
    try                                                                             \
    {                                                                               \
      (void)(expr);                                                                 \
    }                                                                               \
    catch (const exception_type &)                                                  \
    {                                                                               \
      thrown = true;                                                                \
    }                                                                               \
    catch (...)                                                                     \
    {                                                                               \
    }                                                                               \
    CHECK(thrown && #exception_type);                                               \
  } while (0)

void section(const char *name) { std::printf("[%s]\n", name); }

std::string unique_suffix()
{
  return std::to_string(std::chrono::steady_clock::now().time_since_epoch().count() % 1000000000);
}

// Spins until pred() holds or the timeout runs out.
template <typename Pred>
bool spin_until(const rclcpp::Node::SharedPtr &node, Pred pred, std::chrono::milliseconds timeout = 3000ms)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline)
  {
    rclcpp::spin_some(node);
    if (pred()) return true;
    std::this_thread::sleep_for(2ms);
  }
  rclcpp::spin_some(node);
  return pred();
}

// ---------------------------------------------------------------------------
// A node written the usual rclcpp way: derived class, std::bind callbacks.
class ConformanceNode : public rclcpp::Node
{
public:
  explicit ConformanceNode(const std::string &suffix,
                           const rclcpp::NodeOptions &options = rclcpp::NodeOptions())
      : Node("conformance_node", "conf_ns", options), topic_("bind_topic_" + suffix)
  {
    rate_ = this->declare_parameter<double>("rate", 10.0);
    publisher_ = this->create_publisher<std_msgs::msg::Int32>(topic_, 10);
    subscription_ = this->create_subscription<std_msgs::msg::Int32>(
        topic_, 10, std::bind(&ConformanceNode::on_message, this, _1));
    service_ = this->create_service<std_srvs::srv::Trigger>(
        "trigger_" + suffix, std::bind(&ConformanceNode::on_trigger, this, _1, _2));
    timer_ = this->create_wall_timer(10ms, std::bind(&ConformanceNode::on_timer, this));
  }

  double rate_ = 0.0;
  std::atomic<int> received_{0};
  std::atomic<int> ticks_{0};
  std::string topic_;

private:
  void on_message(const std_msgs::msg::Int32::SharedPtr msg) { received_ += msg->data > 0 ? 1 : 0; }
  void on_trigger(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    response->success = true;
    response->message = this->get_name();
  }
  void on_timer()
  {
    ++ticks_;
    std_msgs::msg::Int32 msg;
    msg.data = ticks_;
    publisher_->publish(msg);
  }

  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr publisher_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// ---------------------------------------------------------------------------
void test_node_names(const std::string &suffix)
{
  section("node names");
  auto node = std::make_shared<rclcpp::Node>("names_" + suffix, "/conf_ns");
  CHECK(std::string(node->get_name()) == "names_" + suffix);
  CHECK(std::string(node->get_namespace()) == "/conf_ns");
  CHECK(std::string(node->get_fully_qualified_name()) == "/conf_ns/names_" + suffix);
  // get_name() is a C string, as in rclcpp: both forms below must compile.
  const char *c_name = node->get_name();
  CHECK(c_name != nullptr);
  CHECK(node->get_name() + std::string("_x") == "names_" + suffix + "_x");
  // The node logger is named "<namespace with dots>.<name>".
  CHECK(std::string(node->get_logger().get_name()) == "conf_ns.names_" + suffix);
  auto root = rclcpp::Node::make_shared("root_" + suffix);
  CHECK(std::string(root->get_logger().get_name()) == "root_" + suffix);
  CHECK(std::string(root->get_namespace()) == "/");
  CHECK(std::string(root->get_fully_qualified_name()) == "/root_" + suffix);
}

// ---------------------------------------------------------------------------
bool log_filter_true() { return true; }

void test_logging()
{
  section("logging");
  auto logger = rclcpp::get_logger("conformance");
  CHECK(std::string(logger.get_name()) == "conformance");
  auto child = logger.get_child("child");
  CHECK(std::string(child.get_name()) == "conformance.child");
  CHECK(logger.get_effective_level() == rclcpp::Logger::Level::Info);

  logger.set_level(rclcpp::Logger::Level::Debug);
  CHECK(logger.get_effective_level() == rclcpp::Logger::Level::Debug);
  CHECK(child.get_effective_level() == rclcpp::Logger::Level::Debug);
  child.set_level(rclcpp::Logger::Level::Error);
  CHECK(child.get_effective_level() == rclcpp::Logger::Level::Error);
  logger.set_level(rclcpp::Logger::Level::Info);
  CHECK(logger.get_effective_level() == rclcpp::Logger::Level::Info);

  // Arguments of a disabled log line are not evaluated.
  int evaluated = 0;
  auto count = [&evaluated]() { return ++evaluated; };
  RCLCPP_DEBUG(logger, "hidden %d", count());
  CHECK(evaluated == 0);
  RCLCPP_INFO(logger, "conformance info %d %s %.1f", 1, "two", 3.0);
  CHECK(evaluated == 0);

  // Arguments of an enabled log line are evaluated exactly once.
  int once = 0;
  RCLCPP_INFO(logger, "evaluated once %d", ++once);
  CHECK(once == 1);
  RCLCPP_WARN_EXPRESSION(logger, true, "evaluated once %d %d", ++once, count());
  CHECK(once == 2 && evaluated == 1);
  rclcpp::Clock throttle_clock(RCL_STEADY_TIME);
  RCLCPP_INFO_THROTTLE(logger, throttle_clock, 1, "evaluated once %d", ++once);
  CHECK(once == 3);
  evaluated = 0;

  auto clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
  const std::string text = "std::string";
  for (int i = 0; i < 3; ++i)
  {
    RCLCPP_INFO_ONCE(logger, "once %d", i);
    RCLCPP_WARN_SKIPFIRST(logger, "skipfirst %d", i);
    RCLCPP_INFO_EXPRESSION(logger, i == 2, "expression %d", i);
    RCLCPP_INFO_FUNCTION(logger, &log_filter_true, "function %d", i);
    RCLCPP_INFO_THROTTLE(logger, *clock, 10000, "throttle %d", i);
    RCLCPP_INFO_SKIPFIRST_THROTTLE(logger, *clock, 10000, "skipfirst throttle %d", i);
    RCLCPP_INFO_STREAM(logger, "stream " << i << " " << text);
    RCLCPP_INFO_STREAM_ONCE(logger, "stream once " << i);
    RCLCPP_INFO_STREAM_SKIPFIRST(logger, "stream skipfirst " << i);
    RCLCPP_INFO_STREAM_EXPRESSION(logger, i == 1, "stream expression " << i);
    RCLCPP_INFO_STREAM_FUNCTION(logger, &log_filter_true, "stream function " << i);
    RCLCPP_INFO_STREAM_THROTTLE(logger, *clock, 10000, "stream throttle " << i);
    RCLCPP_INFO_STREAM_SKIPFIRST_THROTTLE(logger, *clock, 10000, "stream skipfirst throttle " << i);
  }
  RCLCPP_INFO(logger, "%s", text.c_str());
  RCLCPP_ERROR(child, "error line");
  RCLCPP_FATAL(child, "fatal line");
  // (rclcpp evaluates a stream before the level check, so streams are not counted here.)
  RCLCPP_DEBUG_STREAM(child, "hidden stream");
  child.set_level(rclcpp::Logger::Level::Unset);
  CHECK(child.get_effective_level() == rclcpp::Logger::Level::Info);
}

// ---------------------------------------------------------------------------
void test_parameters(const std::string &suffix)
{
  section("parameters");
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("overridden", 42), rclcpp::Parameter("required", "given")});
  auto node = std::make_shared<rclcpp::Node>("params_" + suffix, options);

  CHECK(node->declare_parameter<int>("i", 3) == 3);
  CHECK(node->declare_parameter("d", 1.5) == 1.5);
  CHECK(node->declare_parameter<std::string>("s", "text") == "text");
  CHECK(node->declare_parameter<bool>("b", true) == true);
  CHECK((node->declare_parameter<std::vector<int64_t>>("iv", {1, 2, 3}) == std::vector<int64_t>{1, 2, 3}));
  CHECK((node->declare_parameter<std::vector<double>>("dv", {0.5}) == std::vector<double>{0.5}));
  CHECK((node->declare_parameter<std::vector<std::string>>("sv", {"a", "b"}) ==
         std::vector<std::string>{"a", "b"}));
  CHECK(node->declare_parameter<int>("overridden", 1) == 42);
  CHECK(node->declare_parameter<std::string>("required") == "given");
  CHECK_THROWS(node->declare_parameter<int>("missing_override"),
               rclcpp::exceptions::UninitializedStaticallyTypedParameterException);
  CHECK_THROWS(node->declare_parameter<int>("i", 4), rclcpp::exceptions::ParameterAlreadyDeclaredException);

  CHECK(node->has_parameter("i"));
  CHECK(!node->has_parameter("nope"));
  CHECK(node->get_parameter("i").as_int() == 3);
  CHECK(node->get_parameter("d").as_double() == 1.5);
  CHECK(node->get_parameter("s").as_string() == "text");
  CHECK(node->get_parameter("b").as_bool() == true);
  CHECK((node->get_parameter("iv").as_integer_array() == std::vector<int64_t>{1, 2, 3}));
  CHECK((node->get_parameter("dv").as_double_array() == std::vector<double>{0.5}));
  CHECK((node->get_parameter("sv").as_string_array() == std::vector<std::string>{"a", "b"}));
  CHECK(node->get_parameter("i").get_type() == rclcpp::ParameterType::PARAMETER_INTEGER);
  CHECK(node->get_parameter("i").get_type_name() == "integer");
  CHECK(node->get_parameter("i").get_value<int>() == 3);
  CHECK(node->get_parameter("i").get_name() == "i");
  CHECK_THROWS(node->get_parameter("i").as_string(), rclcpp::ParameterTypeException);
  CHECK_THROWS(node->get_parameter("nope"), rclcpp::exceptions::ParameterNotDeclaredException);

  int i_value = 0;
  CHECK(node->get_parameter("i", i_value) && i_value == 3);
  std::string s_value;
  CHECK(node->get_parameter("s", s_value) && s_value == "text");
  rclcpp::Parameter p;
  CHECK(node->get_parameter("d", p) && p.as_double() == 1.5);
  CHECK(!node->get_parameter("nope", i_value));
  int or_value = 0;
  CHECK(!node->get_parameter_or("nope", or_value, 7) && or_value == 7);
  CHECK(node->get_parameter_or("i", 9) == 3);
  CHECK(node->get_parameter_or("nope", 9) == 9);

  rcl_interfaces::msg::SetParametersResult result = node->set_parameter(rclcpp::Parameter("i", 5));
  CHECK(result.successful);
  CHECK(node->get_parameter("i").as_int() == 5);
  auto results = node->set_parameters({rclcpp::Parameter("d", 2.5), rclcpp::Parameter("s", "other")});
  CHECK(results.size() == 2 && results[0].successful && results[1].successful);
  CHECK(node->get_parameter("s").as_string() == "other");
  auto atomic = node->set_parameters_atomically({rclcpp::Parameter("b", false)});
  CHECK(atomic.successful);
  CHECK(node->get_parameter("b").as_bool() == false);

  // Statically typed parameters keep their type.
  auto wrong = node->set_parameter(rclcpp::Parameter("i", "not an int"));
  CHECK(!wrong.successful);
  CHECK(node->get_parameter("i").as_int() == 5);

  // Read-only and range constraints from the descriptor.
  rcl_interfaces::msg::ParameterDescriptor read_only;
  read_only.read_only = true;
  node->declare_parameter("fixed", 1, read_only);
  CHECK(!node->set_parameter(rclcpp::Parameter("fixed", 2)).successful);
  rcl_interfaces::msg::ParameterDescriptor ranged;
  rcl_interfaces::msg::IntegerRange range;
  range.from_value = 0;
  range.to_value = 10;
  range.step = 1;
  ranged.integer_range.push_back(range);
  node->declare_parameter("ranged", 5, ranged);
  CHECK(node->set_parameter(rclcpp::Parameter("ranged", 10)).successful);
  CHECK(!node->set_parameter(rclcpp::Parameter("ranged", 11)).successful);
  rcl_interfaces::msg::ParameterDescriptor dynamic;
  dynamic.dynamic_typing = true;
  node->declare_parameter("dynamic", 1, dynamic);
  CHECK(node->set_parameter(rclcpp::Parameter("dynamic", "now a string")).successful);
  CHECK(node->get_parameter("dynamic").as_string() == "now a string");

  // On-set callbacks can reject a change; the handle removes the callback.
  std::vector<std::string> seen;
  auto handle = node->add_on_set_parameters_callback(
      [&seen](const std::vector<rclcpp::Parameter> &parameters) {
        rcl_interfaces::msg::SetParametersResult r;
        r.successful = true;
        for (const auto &parameter : parameters)
        {
          seen.push_back(parameter.get_name());
          if (parameter.get_name() == "i" && parameter.as_int() < 0)
          {
            r.successful = false;
            r.reason = "negative";
          }
        }
        return r;
      });
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr typed_handle = handle;
  CHECK(typed_handle != nullptr);
  auto rejected = node->set_parameter(rclcpp::Parameter("i", -1));
  CHECK(!rejected.successful && rejected.reason == "negative");
  CHECK(node->get_parameter("i").as_int() == 5);
  CHECK(node->set_parameter(rclcpp::Parameter("i", 6)).successful);
  CHECK(seen.size() == 2);
  node->remove_on_set_parameters_callback(handle.get());
  CHECK(node->set_parameter(rclcpp::Parameter("i", -1)).successful);

  // Post-set callbacks see the applied values.
  int post_calls = 0;
  auto post = node->add_post_set_parameters_callback(
      [&post_calls](const std::vector<rclcpp::Parameter> &) { ++post_calls; });
  node->set_parameter(rclcpp::Parameter("i", 8));
  CHECK(post_calls == 1);
  node->remove_post_set_parameters_callback(post.get());
  // Only dynamically typed parameters can be undeclared.
  CHECK_THROWS(node->undeclare_parameter("d"), rclcpp::exceptions::InvalidParameterTypeException);
  node->undeclare_parameter("dynamic");
  CHECK(!node->has_parameter("dynamic"));
}

// ---------------------------------------------------------------------------
void test_qos()
{
  section("qos");
  rclcpp::QoS depth(10);
  CHECK(depth.depth() == 10);
  CHECK(depth.history() == rclcpp::HistoryPolicy::KeepLast);
  CHECK(depth.reliability() == rclcpp::ReliabilityPolicy::Reliable);
  CHECK(depth.durability() == rclcpp::DurabilityPolicy::Volatile);
  rclcpp::QoS latched = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  CHECK(latched.durability() == rclcpp::DurabilityPolicy::TransientLocal);
  rclcpp::QoS sensor = rclcpp::SensorDataQoS();
  CHECK(sensor.reliability() == rclcpp::ReliabilityPolicy::BestEffort);
  CHECK(sensor.depth() == 5);
  rclcpp::QoS all = rclcpp::QoS(rclcpp::KeepAll());
  CHECK(all.history() == rclcpp::HistoryPolicy::KeepAll);
  rclcpp::QoS changed = rclcpp::QoS(5).best_effort().durability_volatile().keep_last(3);
  CHECK(changed.depth() == 3 && changed.reliability() == rclcpp::ReliabilityPolicy::BestEffort);
  CHECK(rclcpp::SystemDefaultsQoS().depth() >= 0);
}

// ---------------------------------------------------------------------------
struct Receiver
{
  std::atomic<int> count{0};
  void on_message(const std_msgs::msg::String::ConstSharedPtr msg)
  {
    if (!msg->data.empty()) ++count;
  }
};

void test_pubsub(const std::string &suffix)
{
  section("publish / subscribe");
  auto node = std::make_shared<rclcpp::Node>("pubsub_" + suffix);
  const std::string topic = "conf_topic_" + suffix;

  std::atomic<int> shared{0}, const_shared{0}, ref{0}, unique{0};
  std::atomic<int> shared_info{0}, const_shared_info{0}, ref_info{0}, unique_info{0};
  Receiver receiver;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
  const auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
  subscriptions.push_back(node->create_subscription<std_msgs::msg::String>(
      topic, qos, [&](std_msgs::msg::String::SharedPtr msg) { shared += msg->data == "hello" ? 1 : 100; }));
  subscriptions.push_back(node->create_subscription<std_msgs::msg::String>(
      topic, qos, [&](std_msgs::msg::String::ConstSharedPtr msg) { const_shared += msg->data == "hello"; }));
  subscriptions.push_back(node->create_subscription<std_msgs::msg::String>(
      topic, qos, [&](const std_msgs::msg::String &msg) { ref += msg.data == "hello"; }));
  subscriptions.push_back(node->create_subscription<std_msgs::msg::String>(
      topic, qos, [&](std_msgs::msg::String::UniquePtr msg) { unique += msg->data == "hello"; }));
  subscriptions.push_back(node->create_subscription<std_msgs::msg::String>(
      topic, qos, [&](std_msgs::msg::String::SharedPtr msg, const rclcpp::MessageInfo &) {
        shared_info += msg->data == "hello";
      }));
  subscriptions.push_back(node->create_subscription<std_msgs::msg::String>(
      topic, qos, [&](std_msgs::msg::String::ConstSharedPtr msg, const rclcpp::MessageInfo &) {
        const_shared_info += msg->data == "hello";
      }));
  subscriptions.push_back(node->create_subscription<std_msgs::msg::String>(
      topic, qos, [&](const std_msgs::msg::String &msg, const rclcpp::MessageInfo &) {
        ref_info += msg.data == "hello";
      }));
  subscriptions.push_back(node->create_subscription<std_msgs::msg::String>(
      topic, qos, [&](std_msgs::msg::String::UniquePtr msg, const rclcpp::MessageInfo &) {
        unique_info += msg->data == "hello";
      }));
  subscriptions.push_back(node->create_subscription<std_msgs::msg::String>(
      topic, qos, std::bind(&Receiver::on_message, &receiver, _1)));

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher =
      node->create_publisher<std_msgs::msg::String>(topic, qos);
  CHECK(std::string(publisher->get_topic_name()) == "/" + topic);
  CHECK(spin_until(node, [&]() { return publisher->get_subscription_count() == subscriptions.size(); }));
  CHECK(spin_until(node, [&]() { return node->count_subscribers(topic) == subscriptions.size(); }));
  CHECK(spin_until(node, [&]() { return node->count_publishers(topic) == 1; }));

  std_msgs::msg::String msg;
  msg.data = "hello";
  publisher->publish(msg);
  auto owned = std::make_unique<std_msgs::msg::String>();
  owned->data = "hello";
  publisher->publish(std::move(owned));

  auto all_twice = [&]() {
    return shared == 2 && const_shared == 2 && ref == 2 && unique == 2 && shared_info == 2 &&
           const_shared_info == 2 && ref_info == 2 && unique_info == 2 && receiver.count == 2;
  };
  CHECK(spin_until(node, all_twice));
  CHECK(shared == 2);
  CHECK(const_shared == 2);
  CHECK(ref == 2);
  CHECK(unique == 2);
  CHECK(shared_info == 2);
  CHECK(const_shared_info == 2);
  CHECK(ref_info == 2);
  CHECK(unique_info == 2);
  CHECK(receiver.count == 2);

  // Loaned messages: borrow, fill, publish (rclcpp copies when the middleware cannot loan).
  auto int_topic = "conf_loan_" + suffix;
  std::atomic<int> loaned_value{0};
  auto int_sub = node->create_subscription<std_msgs::msg::Int32>(
      int_topic, 10, [&](const std_msgs::msg::Int32 &m) { loaned_value = m.data; });
  auto int_pub = node->create_publisher<std_msgs::msg::Int32>(int_topic, 10);
  CHECK(spin_until(node, [&]() { return int_pub->get_subscription_count() == 1; }));
  (void)int_pub->can_loan_messages();
  auto loaned = int_pub->borrow_loaned_message();
  loaned.get().data = 1234;
  int_pub->publish(std::move(loaned));
  CHECK(spin_until(node, [&]() { return loaned_value == 1234; }));

  // Best effort and SensorDataQoS.
  auto be_topic = "conf_best_effort_" + suffix;
  std::atomic<int> be_count{0};
  auto be_sub = node->create_subscription<std_msgs::msg::Int32>(
      be_topic, rclcpp::SensorDataQoS(), [&](std_msgs::msg::Int32::ConstSharedPtr) { ++be_count; });
  auto be_pub = node->create_publisher<std_msgs::msg::Int32>(be_topic, rclcpp::QoS(5).best_effort());
  CHECK(spin_until(node, [&]() { return be_pub->get_subscription_count() == 1; }));
  std_msgs::msg::Int32 value;
  value.data = 1;
  CHECK(spin_until(node, [&]() {
    be_pub->publish(value);
    return be_count > 0;
  }));

  // Graph queries.
  CHECK(spin_until(node, [&]() {
    auto topics = node->get_topic_names_and_types();
    auto it = topics.find("/" + topic);
    return it != topics.end() &&
           std::find(it->second.begin(), it->second.end(), "std_msgs/msg/String") != it->second.end();
  }));
  CHECK(spin_until(node, [&]() {
    auto names = node->get_node_names();
    return std::find(names.begin(), names.end(), "/pubsub_" + suffix) != names.end();
  }));
}

void test_transient_local(const std::string &suffix)
{
  section("transient local");
  auto node = std::make_shared<rclcpp::Node>("latched_" + suffix);
  const std::string topic = "conf_latched_" + suffix;
  const auto latched = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  auto publisher = node->create_publisher<std_msgs::msg::String>(topic, latched);
  std_msgs::msg::String msg;
  msg.data = "latched";
  publisher->publish(msg);
  std::string received;
  std::mutex mutex;
  auto subscription = node->create_subscription<std_msgs::msg::String>(
      topic, latched, [&](const std_msgs::msg::String &m) {
        std::lock_guard<std::mutex> lock(mutex);
        received = m.data;
      });
  CHECK(spin_until(node, [&]() {
    std::lock_guard<std::mutex> lock(mutex);
    return received == "latched";
  }));
}

// ---------------------------------------------------------------------------
void test_timers(const std::string &suffix)
{
  section("timers");
  auto node = std::make_shared<rclcpp::Node>("timers_" + suffix);
  std::atomic<int> wall{0}, steady{0}, with_ref{0};
  rclcpp::TimerBase::SharedPtr wall_timer = node->create_wall_timer(5ms, [&]() { ++wall; });
  rclcpp::TimerBase::SharedPtr timer = node->create_timer(5ms, [&]() { ++steady; });
  rclcpp::TimerBase::SharedPtr ref_timer = node->create_wall_timer(5ms, [&](rclcpp::TimerBase &t) {
    if (++with_ref == 3) t.cancel();
  });
  CHECK(spin_until(node, [&]() { return wall >= 3 && steady >= 3 && with_ref >= 3; }));
  CHECK(ref_timer->is_canceled());
  wall_timer->cancel();
  CHECK(wall_timer->is_canceled());
  const int frozen = wall;
  spin_until(node, []() { return false; }, 50ms);
  CHECK(wall == frozen);
  wall_timer->reset();
  CHECK(!wall_timer->is_canceled());
  CHECK(spin_until(node, [&]() { return wall > frozen; }));
  CHECK(with_ref == 3);
}

// ---------------------------------------------------------------------------
void test_services(const std::string &suffix)
{
  section("services");
  auto node = std::make_shared<rclcpp::Node>("services_" + suffix);
  const std::string name = "conf_set_bool_" + suffix;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr service = node->create_service<std_srvs::srv::SetBool>(
      name, [](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
               std::shared_ptr<std_srvs::srv::SetBool::Response> response) {
        response->success = request->data;
        response->message = request->data ? "on" : "off";
      });
  auto header_service = node->create_service<std_srvs::srv::Trigger>(
      "conf_trigger_" + suffix, [](const std::shared_ptr<rmw_request_id_t> header,
                                   const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                                   std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        response->success = header != nullptr;
        response->message = "with header";
      });

  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr client = node->create_client<std_srvs::srv::SetBool>(name);
  CHECK(client->wait_for_service(5s));
  CHECK(client->service_is_ready());
  auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
  request->data = true;
  auto future = client->async_send_request(request);
  CHECK(rclcpp::spin_until_future_complete(node, future, 5s) == rclcpp::FutureReturnCode::SUCCESS);
  auto response = future.get();
  CHECK(response && response->success && response->message == "on");

  std::atomic<bool> callback_done{false};
  std::string callback_message;
  request->data = false;
  client->async_send_request(request, [&](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture f) {
    callback_message = f.get()->message;
    callback_done = true;
  });
  CHECK(spin_until(node, [&]() { return callback_done.load(); }, 5000ms));
  CHECK(callback_message == "off");

  auto trigger = node->create_client<std_srvs::srv::Trigger>("conf_trigger_" + suffix);
  CHECK(trigger->wait_for_service(5s));
  auto trigger_future = trigger->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  CHECK(rclcpp::spin_until_future_complete(node, trigger_future, 5s) == rclcpp::FutureReturnCode::SUCCESS);
  auto trigger_response = trigger_future.get();  // rclcpp's future is single-use
  CHECK(trigger_response->success && trigger_response->message == "with header");

  auto absent = node->create_client<std_srvs::srv::SetBool>("conf_absent_" + suffix);
  CHECK(!absent->wait_for_service(100ms));
  CHECK(!absent->service_is_ready());
}

// ---------------------------------------------------------------------------
void test_time()
{
  section("time / duration / clock / rate");
  rclcpp::Time t(1, 500000000, RCL_ROS_TIME);
  CHECK(t.nanoseconds() == 1500000000LL);
  CHECK(t.seconds() == 1.5);
  CHECK(t.get_clock_type() == RCL_ROS_TIME);
  rclcpp::Time system_time(5000);
  CHECK(system_time.get_clock_type() == RCL_SYSTEM_TIME);
  rclcpp::Time steady_time(int64_t{5000}, RCL_STEADY_TIME);
  CHECK(steady_time.get_clock_type() == RCL_STEADY_TIME);

  builtin_interfaces::msg::Time stamp = t;
  CHECK(stamp.sec == 1 && stamp.nanosec == 500000000u);
  rclcpp::Time from_msg(stamp);
  CHECK(from_msg == t);
  CHECK(from_msg.get_clock_type() == RCL_ROS_TIME);

  auto d = rclcpp::Duration::from_seconds(0.25);
  CHECK(d.nanoseconds() == 250000000LL);
  CHECK(rclcpp::Duration(1, 0).seconds() == 1.0);
  CHECK(rclcpp::Duration(std::chrono::milliseconds(20)).nanoseconds() == 20000000LL);
  CHECK(rclcpp::Duration::from_nanoseconds(7).nanoseconds() == 7);
  CHECK((t + d).nanoseconds() == 1750000000LL);
  CHECK((t - d).nanoseconds() == 1250000000LL);
  CHECK((t - rclcpp::Time(1, 0, RCL_ROS_TIME)).nanoseconds() == 500000000LL);
  CHECK((d * 2.0).nanoseconds() == 500000000LL);
  CHECK(d + d == rclcpp::Duration::from_seconds(0.5));
  CHECK(d < rclcpp::Duration(1, 0));
  CHECK(d.to_chrono<std::chrono::milliseconds>() == 250ms);
  builtin_interfaces::msg::Duration duration_msg = d;
  CHECK(duration_msg.sec == 0 && duration_msg.nanosec == 250000000u);
  rclcpp::Time moved = t;
  moved += d;
  CHECK(moved.nanoseconds() == 1750000000LL);

  rclcpp::Clock steady(RCL_STEADY_TIME);
  CHECK(steady.get_clock_type() == RCL_STEADY_TIME);
  auto before = steady.now();
  rclcpp::Rate rate(200);
  rate.sleep();
  rate.sleep();
  CHECK((steady.now() - before).nanoseconds() >= 5000000LL);
  rclcpp::WallRate wall_rate(std::chrono::milliseconds(2));
  wall_rate.sleep();
  CHECK(rclcpp::Clock().get_clock_type() == RCL_SYSTEM_TIME);
}

void test_node_time(const std::string &suffix)
{
  section("node clock");
  auto node = std::make_shared<rclcpp::Node>("clock_" + suffix);
  auto now = node->now();
  CHECK(now.nanoseconds() > 0);
  CHECK(now.get_clock_type() == RCL_ROS_TIME);
  rclcpp::Clock::SharedPtr clock = node->get_clock();
  CHECK(clock->get_clock_type() == RCL_ROS_TIME);
  CHECK(clock->now() >= now);
}

// ---------------------------------------------------------------------------
void test_serialization()
{
  section("serialization");
  rclcpp::Serialization<std_msgs::msg::String> serializer;
  std_msgs::msg::String in;
  in.data = "serialized";
  rclcpp::SerializedMessage serialized;
  serializer.serialize_message(&in, &serialized);
  CHECK(serialized.size() > in.data.size());
  std_msgs::msg::String out;
  serializer.deserialize_message(&serialized, &out);
  CHECK(out.data == "serialized");
}

// ---------------------------------------------------------------------------
void test_executors(const std::string &suffix)
{
  section("executors");
  auto a = std::make_shared<rclcpp::Node>("exec_a_" + suffix);
  auto b = std::make_shared<rclcpp::Node>("exec_b_" + suffix);
  std::atomic<int> ticks_a{0}, ticks_b{0};
  auto timer_a = a->create_wall_timer(5ms, [&]() { ++ticks_a; });
  auto timer_b = b->create_wall_timer(5ms, [&]() { ++ticks_b; });

  rclcpp::executors::SingleThreadedExecutor single;
  single.add_node(a);
  single.add_node(b);
  std::promise<void> promise;
  std::shared_future<void> done = promise.get_future().share();
  auto finisher = a->create_wall_timer(30ms, [&]() {
    static bool set = false;
    if (!set) promise.set_value();
    set = true;
  });
  CHECK(single.spin_until_future_complete(done, 5s) == rclcpp::FutureReturnCode::SUCCESS);
  single.spin_some();
  CHECK(ticks_a > 0 && ticks_b > 0);
  single.remove_node(b);
  single.remove_node(a);
  finisher->cancel();

  // A future that never completes times out.
  std::promise<int> never;
  auto never_future = never.get_future().share();
  CHECK(rclcpp::spin_until_future_complete(a, never_future, 30ms) == rclcpp::FutureReturnCode::TIMEOUT);

  // The executor's spin() returns after cancel().
  rclcpp::executors::SingleThreadedExecutor spinner;
  spinner.add_node(b);
  const int before = ticks_b;
  std::thread thread([&]() { spinner.spin(); });
  std::this_thread::sleep_for(60ms);
  spinner.cancel();
  thread.join();
  CHECK(ticks_b > before);
}

double thread_cpu_ms()
{
  timespec ts{};
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
  return static_cast<double>(ts.tv_sec) * 1e3 + static_cast<double>(ts.tv_nsec) / 1e6;
}

// spin_once(timeout) waits for work up to the timeout without burning CPU and returns early when
// work arrives; spin_all(max) runs what is ready and does not wait.
void test_spin_once(const std::string &suffix)
{
  section("spin_once / spin_all");
  using clock = std::chrono::steady_clock;
  // No work: about 100 ms, a few ms of CPU. (rclcpp also wakes for its own events, e.g. the
  // node being added, so the first calls may return early.)
  {
    auto idle_node = std::make_shared<rclcpp::Node>("spin_once_idle_" + suffix);
    rclcpp::executors::SingleThreadedExecutor idle_exec;
    idle_exec.add_node(idle_node);
    std::chrono::milliseconds idle{0};
    double idle_cpu = 1e9;
    for (int attempt = 0; attempt < 10 && idle < 90ms; ++attempt)
    {
      const auto t0 = clock::now();
      const double c0 = thread_cpu_ms();
      idle_exec.spin_once(100ms);
      idle = std::chrono::duration_cast<std::chrono::milliseconds>(clock::now() - t0);
      idle_cpu = thread_cpu_ms() - c0;
    }
    std::printf("  (spin_once(100ms) idle: %lld ms, %.1f ms CPU)\n", static_cast<long long>(idle.count()), idle_cpu);
    CHECK(idle >= 90ms && idle < 400ms);
    CHECK(idle_cpu < 40.0);
  }

  auto node = std::make_shared<rclcpp::Node>("spin_once_" + suffix);
  const std::string topic = "spin_once_topic_" + suffix;
  std::atomic<int> received{0};
  auto subscription = node->create_subscription<std_msgs::msg::Int32>(
      topic, 10, [&](std_msgs::msg::Int32::ConstSharedPtr) { ++received; });
  auto publisher = node->create_publisher<std_msgs::msg::Int32>(topic, 10);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  exec.spin_some();

  // A message published during the wait ends it early.
  std::thread later([&]() {
    std::this_thread::sleep_for(50ms);
    std_msgs::msg::Int32 msg;
    msg.data = 1;
    publisher->publish(msg);
  });
  const auto t0 = clock::now();
  for (int i = 0; i < 20 && received == 0 && clock::now() - t0 < 2500ms; ++i) exec.spin_once(3s);
  const auto early = clock::now() - t0;
  later.join();
  CHECK(received == 1);
  CHECK(early < 1500ms);

  // spin_all: does not wait without work, runs everything that is ready.
  const auto t1 = clock::now();
  exec.spin_all(200ms);
  CHECK(clock::now() - t1 < 150ms);
  for (int i = 0; i < 3; ++i)
  {
    std_msgs::msg::Int32 msg;
    msg.data = i;
    publisher->publish(msg);
  }
  std::this_thread::sleep_for(200ms);
  exec.spin_all(1s);
  CHECK(received == 4);

  // The same on a MultiThreadedExecutor.
  auto other = std::make_shared<rclcpp::Node>("spin_once_mt_" + suffix);
  rclcpp::executors::MultiThreadedExecutor multi;
  multi.add_node(other);
  std::chrono::milliseconds idle_mt{0};
  for (int attempt = 0; attempt < 10 && idle_mt < 45ms; ++attempt)
  {
    const auto t2 = clock::now();
    multi.spin_once(50ms);
    idle_mt = std::chrono::duration_cast<std::chrono::milliseconds>(clock::now() - t2);
  }
  CHECK(idle_mt >= 45ms && idle_mt < 300ms);
}

// Callbacks of one MutuallyExclusive group never overlap, even on a MultiThreadedExecutor.
void test_callback_groups(const std::string &suffix)
{
  section("callback groups");
  auto node = std::make_shared<rclcpp::Node>("groups_" + suffix);
  rclcpp::CallbackGroup::SharedPtr exclusive =
      node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::CallbackGroup::SharedPtr reentrant = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  CHECK(exclusive->type() == rclcpp::CallbackGroupType::MutuallyExclusive);
  CHECK(reentrant->type() == rclcpp::CallbackGroupType::Reentrant);

  std::atomic<int> exclusive_active{0}, exclusive_max{0}, exclusive_runs{0};
  std::atomic<int> reentrant_active{0}, reentrant_max{0}, reentrant_runs{0};
  auto track = [](std::atomic<int> &active, std::atomic<int> &max, std::atomic<int> &runs) {
    const int now = ++active;
    int seen = max.load();
    while (now > seen && !max.compare_exchange_weak(seen, now)) {}
    std::this_thread::sleep_for(15ms);
    --active;
    ++runs;
  };
  auto t1 = node->create_wall_timer(2ms, [&]() { track(exclusive_active, exclusive_max, exclusive_runs); }, exclusive);
  auto t2 = node->create_wall_timer(2ms, [&]() { track(exclusive_active, exclusive_max, exclusive_runs); }, exclusive);
  auto r1 = node->create_wall_timer(2ms, [&]() { track(reentrant_active, reentrant_max, reentrant_runs); }, reentrant);

  // Subscriptions, services and clients take a group too.
  rclcpp::SubscriptionOptions options;
  options.callback_group = exclusive;
  std::atomic<int> grouped_messages{0};
  auto grouped_sub = node->create_subscription<std_msgs::msg::Int32>(
      "conf_grouped_" + suffix, 10, [&](std_msgs::msg::Int32::ConstSharedPtr) { ++grouped_messages; }, options);
  auto grouped_service = node->create_service<std_srvs::srv::Trigger>(
      "conf_grouped_srv_" + suffix,
      [](const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> r) {
        r->success = true;
      },
      rclcpp::ServicesQoS(), exclusive);
  auto grouped_client =
      node->create_client<std_srvs::srv::Trigger>("conf_grouped_srv_" + suffix, rclcpp::ServicesQoS(), reentrant);
  (void)grouped_sub;
  (void)grouped_service;
  (void)grouped_client;

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  std::thread thread([&]() { executor.spin(); });
  std::this_thread::sleep_for(400ms);
  executor.cancel();
  thread.join();
  CHECK(exclusive_runs > 3);
  CHECK(exclusive_max == 1);
  CHECK(reentrant_runs > 3);
#ifdef CONFORMANCE_REAL_RCLCPP
  // rclcpp runs a Reentrant group's callbacks in parallel; LWRCL runs each node's
  // callbacks one at a time (documented difference).
  CHECK(reentrant_max > 1);
#endif
  (void)t1;
  (void)t2;
  (void)r1;
}

// ---------------------------------------------------------------------------
void test_derived_node(const std::string &suffix)
{
  section("derived node with std::bind");
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("rate", 25.0)});
  auto node = std::make_shared<ConformanceNode>(suffix, options);
  CHECK(node->rate_ == 25.0);
  rclcpp::Node::SharedPtr base = node;
  CHECK(spin_until(base, [&]() { return node->received_ >= 2 && node->ticks_ >= 2; }));
  auto client = base->create_client<std_srvs::srv::Trigger>("trigger_" + suffix);
  CHECK(client->wait_for_service(5s));
  auto future = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  CHECK(rclcpp::spin_until_future_complete(base, future, 5s) == rclcpp::FutureReturnCode::SUCCESS);
  CHECK(future.get()->message == "conformance_node");
}

// spin() returns after shutdown, and ok() becomes false.
void test_spin_and_shutdown(const std::string &suffix)
{
  section("spin / shutdown");
  auto node = std::make_shared<rclcpp::Node>("shutdown_" + suffix);
  std::atomic<int> ticks{0};
  auto timer = node->create_wall_timer(5ms, [&]() {
    if (++ticks == 5) rclcpp::shutdown();
  });
  rclcpp::spin(node);
  CHECK(ticks >= 5);
  CHECK(!rclcpp::ok());
}
} // namespace

int main(int argc, char **argv)
{
  std::setvbuf(stdout, nullptr, _IOLBF, 0);
  // ROS arguments as a launch file would pass them: a per-logger level.
  std::vector<const char *> args(argv, argv + argc);
  for (const char *extra : {"--ros-args", "--log-level", "conformance.args:=debug", "--"}) args.push_back(extra);
  rclcpp::init(static_cast<int>(args.size()), args.data());
  CHECK(rclcpp::ok());
  CHECK(rclcpp::get_logger("conformance.args").get_effective_level() == rclcpp::Logger::Level::Debug);
  CHECK(rclcpp::get_logger("conformance.args.child").get_effective_level() == rclcpp::Logger::Level::Debug);
  CHECK(rclcpp::remove_ros_arguments(static_cast<int>(args.size()), args.data()).size() ==
        static_cast<size_t>(argc));
  const auto suffix = unique_suffix();
#ifdef CONFORMANCE_REAL_RCLCPP
  std::printf("rclcpp conformance: real rclcpp\n");
#else
  std::printf("rclcpp conformance: LWRCL\n");
#endif
  test_node_names(suffix);
  test_logging();
  test_parameters(suffix);
  test_qos();
  test_pubsub(suffix);
  test_transient_local(suffix);
  test_timers(suffix);
  test_services(suffix);
  test_time();
  test_node_time(suffix);
  test_serialization();
  test_executors(suffix);
  test_spin_once(suffix);
  test_callback_groups(suffix);
  test_derived_node(suffix);
  test_spin_and_shutdown(suffix);
  std::printf("%d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
