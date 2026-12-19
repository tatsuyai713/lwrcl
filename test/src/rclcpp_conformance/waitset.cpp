// rclcpp::WaitSet / ThreadSafeWaitSet (add/remove subscription, guard condition, timer; wait with
// Ready / Timeout / Empty; get_wait_set) and rclcpp::GuardCondition (trigger,
// set_on_trigger_callback).
#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "conformance.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  const std::string suffix = conformance::unique_suffix();
  auto node = std::make_shared<rclcpp::Node>("waitset_" + suffix);

  conformance::section("empty wait set");
  {
    rclcpp::WaitSet wait_set;
    auto result = wait_set.wait(100ms);
    CHECK(result.kind() == rclcpp::WaitResultKind::Empty);
  }

  conformance::section("guard condition");
  {
    auto guard = std::make_shared<rclcpp::GuardCondition>();
    rclcpp::WaitSet wait_set;
    wait_set.add_guard_condition(guard);
    CHECK_THROWS(wait_set.add_guard_condition(guard), std::runtime_error);
    auto start = Clock::now();
    auto result = wait_set.wait(100ms);
    CHECK(result.kind() == rclcpp::WaitResultKind::Timeout);
    CHECK(Clock::now() - start >= 80ms);
    std::thread trigger([&] {
      std::this_thread::sleep_for(50ms);
      guard->trigger();
    });
    start = Clock::now();
    auto ready = wait_set.wait(5s);
    trigger.join();
    CHECK(ready.kind() == rclcpp::WaitResultKind::Ready);
    CHECK(Clock::now() - start < 2s);
    CHECK(&ready.get_wait_set() == &wait_set);
    // The wait that reported the trigger reset it.
    CHECK(wait_set.wait(50ms).kind() == rclcpp::WaitResultKind::Timeout);
    wait_set.remove_guard_condition(guard);
    CHECK_THROWS(wait_set.remove_guard_condition(guard), std::runtime_error);
    CHECK(wait_set.wait(10ms).kind() == rclcpp::WaitResultKind::Empty);

    // Triggers before the callback is set are reported to it at once.
    rclcpp::GuardCondition with_callback;
    with_callback.trigger();
    with_callback.trigger();
    size_t reported = 0;
    with_callback.set_on_trigger_callback([&](size_t count) { reported += count; });
    CHECK(reported == 2u);
    with_callback.trigger();
    CHECK(reported == 3u);
  }

  conformance::section("subscription");
  {
    const std::string topic = "/waitset_topic_" + suffix;
    auto sub = node->create_subscription<std_msgs::msg::String>(topic, 10, [](std_msgs::msg::String::ConstSharedPtr) {});
    auto pub = node->create_publisher<std_msgs::msg::String>(topic, 10);
    auto guard = std::make_shared<rclcpp::GuardCondition>();
    rclcpp::WaitSet wait_set({}, {guard});
    wait_set.add_subscription(sub);
    for (int i = 0; i < 200 && pub->get_subscription_count() == 0; ++i) std::this_thread::sleep_for(10ms);
    CHECK(wait_set.wait(50ms).kind() == rclcpp::WaitResultKind::Timeout);
    std_msgs::msg::String msg;
    msg.data = "waitset";
    pub->publish(msg);
    auto result = wait_set.wait(5s);
    CHECK(result.kind() == rclcpp::WaitResultKind::Ready);
    {
      rclcpp::WaitSet from_constructor({{sub}});  // the constructor form of rclcpp
      CHECK(from_constructor.wait(5s).kind() == rclcpp::WaitResultKind::Ready);
    }
    std_msgs::msg::String out;
    rclcpp::MessageInfo info;
    CHECK(sub->take(out, info));
    CHECK(out.data == "waitset");
    wait_set.remove_subscription(sub);
    CHECK_THROWS(wait_set.remove_subscription(sub), std::runtime_error);
  }

  conformance::section("timer");
  {
    std::atomic<int> ticks{0};
    auto timer = node->create_wall_timer(20ms, [&] { ++ticks; });
    rclcpp::WaitSet wait_set;
    wait_set.add_timer(timer);
    CHECK_THROWS(wait_set.add_timer(timer), std::runtime_error);
    auto start = Clock::now();
    CHECK(wait_set.wait(2s).kind() == rclcpp::WaitResultKind::Ready);
    CHECK(Clock::now() - start < 1s);
    wait_set.remove_timer(timer);
  }

  conformance::section("ThreadSafeWaitSet");
  {
    auto guard = std::make_shared<rclcpp::GuardCondition>();
    rclcpp::ThreadSafeWaitSet wait_set;
    wait_set.add_guard_condition(guard);
    std::thread trigger([&] {
      std::this_thread::sleep_for(20ms);
      guard->trigger();
    });
    CHECK(wait_set.wait(5s).kind() == rclcpp::WaitResultKind::Ready);
    trigger.join();
    wait_set.remove_guard_condition(guard);
  }

  rclcpp::shutdown();
  return conformance::finish();
}
