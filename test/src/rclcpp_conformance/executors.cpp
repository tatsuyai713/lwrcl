// rclcpp::Executor API (add/remove node and callback groups, spin_some/spin_all/spin_once with real
// timeouts, spin_until_future_complete, cancel/is_spinning), Single/Static/MultiThreaded/Events
// executors, callback groups (automatically_add_to_executor_with_node, MutuallyExclusive never
// overlapping, Reentrant overlapping under MultiThreadedExecutor), Rate/WallRate and TimerBase.
#include <algorithm>
#include <atomic>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "conformance.hpp"
#include "std_msgs/msg/string.hpp"
#ifdef CONFORMANCE_REAL_RCLCPP
#include "rclcpp/experimental/executors/events_executor/events_executor.hpp"
#endif

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

// add_callback_group() takes the node base interface in rclcpp; LWRCL takes the node.
template <typename NodePtr>
auto node_handle(const NodePtr &node)
{
#ifdef CONFORMANCE_REAL_RCLCPP
  return node->get_node_base_interface();
#else
  return node;
#endif
}

static bool contains(const std::vector<rclcpp::CallbackGroup::WeakPtr> &groups, const rclcpp::CallbackGroup::SharedPtr &g)
{
  return std::any_of(groups.begin(), groups.end(), [&](const rclcpp::CallbackGroup::WeakPtr &w) { return w.lock() == g; });
}

// Two timers in `group` whose callbacks sleep; returns the highest number of callbacks that ran at
// the same time while a MultiThreadedExecutor with 4 threads spun for `duration`.
static int max_overlap(const std::string &suffix, rclcpp::CallbackGroupType type, int timers)
{
  auto node = std::make_shared<rclcpp::Node>("overlap_" + suffix);
  auto group = node->create_callback_group(type);
  std::atomic<int> running{0};
  std::atomic<int> peak{0};
  std::atomic<int> calls{0};
  auto body = [&]() {
    const int now = ++running;
    int seen = peak.load();
    while (now > seen && !peak.compare_exchange_weak(seen, now)) {}
    ++calls;
    std::this_thread::sleep_for(40ms);
    --running;
  };
  std::vector<rclcpp::TimerBase::SharedPtr> keep;
  for (int i = 0; i < timers; ++i) keep.push_back(node->create_wall_timer(5ms, body, group));
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  CHECK(executor.get_number_of_threads() == 4u);
  executor.add_node(node);
  std::thread spinner([&] { executor.spin(); });
  std::this_thread::sleep_for(600ms);
  executor.cancel();
  spinner.join();
  CHECK(calls.load() >= 4);
  return peak.load();
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  const std::string suffix = conformance::unique_suffix();

  conformance::section("Executor base and node membership");
  {
    auto node = std::make_shared<rclcpp::Node>("exec_" + suffix);
    std::shared_ptr<rclcpp::Executor> executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    CHECK(!executor->is_spinning());
    executor->add_node(node);
    CHECK_THROWS(executor->add_node(node), std::runtime_error);
    rclcpp::executors::SingleThreadedExecutor other;
    CHECK_THROWS(other.add_node(node), std::runtime_error);
    auto all = executor->get_all_callback_groups();
    CHECK(contains(all, node_handle(node)->get_default_callback_group()));
    CHECK(contains(executor->get_automatically_added_callback_groups_from_nodes(), node_handle(node)->get_default_callback_group()));
    CHECK(executor->get_manually_added_callback_groups().empty());
    executor->remove_node(node);
    CHECK_THROWS(executor->remove_node(node), std::runtime_error);
    other.add_node(node);  // free again
    other.remove_node(node);
    {
      rclcpp::executors::SingleThreadedExecutor scoped;
      scoped.add_node(node);
    }
    other.add_node(node);  // the destroyed executor released the node
    other.remove_node(node);
  }

  conformance::section("spin_once / spin_some / spin_all timeouts");
  {
    auto node = std::make_shared<rclcpp::Node>("timeouts_" + suffix);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    // Idle: spin_once(timeout) returns after about the timeout (rclcpp may return early once for
    // its own notifications, so the longest of a few calls is checked).
    auto start = Clock::now();
    auto longest = Clock::duration::zero();
    for (int i = 0; i < 20 && longest < 80ms; ++i)
    {
      const auto call = Clock::now();
      executor.spin_once(100ms);
      longest = std::max(longest, Clock::now() - call);
    }
    std::printf("  (longest idle spin_once %lld ms)\n", (long long)std::chrono::duration_cast<std::chrono::milliseconds>(longest).count());
    CHECK(longest >= 80ms);
    CHECK(Clock::now() - start < 3000ms);
    start = Clock::now();
    executor.spin_some(50ms);
    executor.spin_all(20ms);
    executor.spin_some();
    CHECK(Clock::now() - start < 500ms);
    CHECK_THROWS(executor.spin_all(-1ms), std::invalid_argument);
    std::atomic<int> ticks{0};
    auto timer = node->create_wall_timer(20ms, [&] { ++ticks; });
    start = Clock::now();
    for (int i = 0; i < 4 && ticks.load() == 0; ++i) executor.spin_once(2s);  // returns once work ran
    CHECK(ticks.load() == 1);
    CHECK(Clock::now() - start < 1000ms);
    executor.spin_node_some(std::make_shared<rclcpp::Node>("spin_node_" + suffix));
  }

  conformance::section("spin_until_future_complete");
  {
    auto node = std::make_shared<rclcpp::Node>("future_" + suffix);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::promise<int> never;
    auto never_future = never.get_future();
    auto start = Clock::now();
    CHECK(executor.spin_until_future_complete(never_future, 100ms) == rclcpp::FutureReturnCode::TIMEOUT);
    CHECK(Clock::now() - start >= 80ms);
    std::promise<int> later;
    std::shared_future<int> later_future = later.get_future().share();
    std::thread setter([&] {
      std::this_thread::sleep_for(50ms);
      later.set_value(7);
    });
    CHECK(executor.spin_until_future_complete(later_future, 5s) == rclcpp::FutureReturnCode::SUCCESS);
    setter.join();
    CHECK(later_future.get() == 7);
    // A timer makes the future ready from inside the executor.
    std::promise<void> from_timer;
    auto timer_future = from_timer.get_future();
    bool set = false;
    auto timer = node->create_wall_timer(10ms, [&] {
      if (!set) from_timer.set_value();
      set = true;
    });
    CHECK(executor.spin_until_future_complete(timer_future, 5s) == rclcpp::FutureReturnCode::SUCCESS);
    executor.remove_node(node);
    std::promise<int> free_promise;
    auto free_future = free_promise.get_future();
    free_promise.set_value(1);
    CHECK(rclcpp::spin_until_future_complete(node, free_future, 1s) == rclcpp::FutureReturnCode::SUCCESS);
  }

  conformance::section("cancel / is_spinning");
  {
    auto node = std::make_shared<rclcpp::Node>("cancel_" + suffix);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner([&] { executor.spin(); });
    const auto deadline = Clock::now() + 2s;
    while (!executor.is_spinning() && Clock::now() < deadline) std::this_thread::sleep_for(1ms);
    CHECK(executor.is_spinning());
    CHECK_THROWS(executor.spin_some(), std::runtime_error);
    executor.cancel();
    spinner.join();
    CHECK(!executor.is_spinning());
  }

  conformance::section("callback groups and executors");
  {
    auto node = std::make_shared<rclcpp::Node>("groups_" + suffix);
    auto automatic = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    auto manual = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    CHECK(automatic->automatically_add_to_executor_with_node());
    CHECK(!manual->automatically_add_to_executor_with_node());
    CHECK(manual->type() == rclcpp::CallbackGroupType::MutuallyExclusive);
    std::atomic<int> automatic_ticks{0};
    std::atomic<int> manual_ticks{0};
    auto t1 = node->create_wall_timer(10ms, [&] { ++automatic_ticks; }, automatic);
    auto t2 = node->create_wall_timer(10ms, [&] { ++manual_ticks; }, manual);
    rclcpp::executors::SingleThreadedExecutor node_executor;
    node_executor.add_node(node);
    CHECK(contains(node_executor.get_automatically_added_callback_groups_from_nodes(), automatic));
    CHECK(!contains(node_executor.get_all_callback_groups(), manual));
    auto deadline = Clock::now() + 300ms;
    while (Clock::now() < deadline) node_executor.spin_once(20ms);
    CHECK(automatic_ticks.load() > 0);
    CHECK(manual_ticks.load() == 0);  // never added to an executor: never runs

    rclcpp::executors::SingleThreadedExecutor group_executor;
    group_executor.add_callback_group(manual, node_handle(node));
    CHECK(contains(group_executor.get_manually_added_callback_groups(), manual));
    CHECK(manual->get_associated_with_executor_atomic().load());
    CHECK_THROWS(node_executor.add_callback_group(manual, node_handle(node)), std::runtime_error);
    const int automatic_before = automatic_ticks.load();
    deadline = Clock::now() + 300ms;
    while (Clock::now() < deadline) group_executor.spin_once(20ms);
    CHECK(manual_ticks.load() > 0);
    CHECK(automatic_ticks.load() == automatic_before);  // the group executor runs only its group
    group_executor.remove_callback_group(manual);
    CHECK(!manual->get_associated_with_executor_atomic().load());
    CHECK(group_executor.get_manually_added_callback_groups().empty());

    // A subscription in a manually added group: delivered by the group's executor only.
    auto sub_group = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant, false);
    std::atomic<int> received{0};
    rclcpp::SubscriptionOptions options;
    options.callback_group = sub_group;
    auto topic = "/groups_topic_" + suffix;
    auto sub = node->create_subscription<std_msgs::msg::String>(
        topic, 10, [&](std_msgs::msg::String::ConstSharedPtr) { ++received; }, options);
    auto pub = node->create_publisher<std_msgs::msg::String>(topic, 10);
    std_msgs::msg::String msg;
    msg.data = "x";
    for (int i = 0; i < 100 && pub->get_subscription_count() == 0; ++i) std::this_thread::sleep_for(10ms);
    pub->publish(msg);
    deadline = Clock::now() + 300ms;
    while (Clock::now() < deadline) node_executor.spin_once(20ms);
    CHECK(received.load() == 0);
    group_executor.add_callback_group(sub_group, node_handle(node));
    deadline = Clock::now() + 3s;
    while (received.load() == 0 && Clock::now() < deadline) group_executor.spin_once(20ms);
    CHECK(received.load() == 1);
  }

  conformance::section("MultiThreadedExecutor: Reentrant overlaps, MutuallyExclusive never does");
  {
    const int reentrant = max_overlap(suffix + "_r", rclcpp::CallbackGroupType::Reentrant, 3);
    std::printf("  (reentrant peak %d)\n", reentrant);
    CHECK(reentrant >= 2);
    const int exclusive = max_overlap(suffix + "_x", rclcpp::CallbackGroupType::MutuallyExclusive, 3);
    std::printf("  (mutually exclusive peak %d)\n", exclusive);
    CHECK(exclusive == 1);
  }

  conformance::section("other executor types");
  {
    auto node = std::make_shared<rclcpp::Node>("types_" + suffix);
    std::atomic<int> ticks{0};
    auto timer = node->create_wall_timer(5ms, [&] { ++ticks; });
    rclcpp::executors::MultiThreadedExecutor mt(rclcpp::ExecutorOptions(), 2, false, 10ms);
    CHECK(mt.get_number_of_threads() == 2u);
    rclcpp::executors::MultiThreadedExecutor mt_default;
    CHECK(mt_default.get_number_of_threads() >= 2u);
    {
      rclcpp::executors::StaticSingleThreadedExecutor executor;
      executor.add_node(node);
      const auto deadline = Clock::now() + 2s;
      while (ticks.load() == 0 && Clock::now() < deadline) executor.spin_once(20ms);
      CHECK(ticks.load() > 0);
      executor.remove_node(node);
    }
    {
      rclcpp::experimental::executors::EventsExecutor executor;
      executor.add_node(node);
      const int before = ticks.load();
      const auto deadline = Clock::now() + 2s;
      while (ticks.load() == before && Clock::now() < deadline) executor.spin_once(20ms);
      CHECK(ticks.load() > before);
      executor.remove_node(node);
    }
    {
      mt.add_node(node);
      const int before = ticks.load();
      std::thread spinner([&] { mt.spin(); });
      std::this_thread::sleep_for(100ms);
      mt.cancel();
      spinner.join();
      CHECK(ticks.load() > before);
    }
  }

  conformance::section("Rate / WallRate / TimerBase");
  {
    rclcpp::Rate rate(100.0);
    CHECK(rate.period() == std::chrono::nanoseconds(10ms));
    auto start = Clock::now();
    CHECK(rate.sleep());
    CHECK(Clock::now() - start < 200ms);
    rate.reset();
    rclcpp::WallRate wall(rclcpp::Duration(20ms));
    CHECK(wall.period() == std::chrono::nanoseconds(20ms));
    CHECK(wall.sleep());
    rclcpp::Rate::SharedPtr shared = std::make_shared<rclcpp::Rate>(50.0);
    CHECK(shared->period() == std::chrono::nanoseconds(20ms));
    CHECK(rclcpp::sleep_for(1ms));

    auto node = std::make_shared<rclcpp::Node>("timer_" + suffix);
    int ticks = 0;
    auto timer = node->create_wall_timer(1h, [&] { ++ticks; });
    CHECK(timer->is_steady());
    CHECK(!timer->is_canceled());
    CHECK(timer->time_until_trigger() > std::chrono::nanoseconds(30min));
    timer->cancel();
    CHECK(timer->is_canceled());
    timer->reset();
    CHECK(!timer->is_canceled());
    CHECK(!timer->exchange_in_use_by_wait_set_state(true));
    CHECK(timer->exchange_in_use_by_wait_set_state(false));
    auto data = timer->call();
    CHECK(data != nullptr);
    timer->execute_callback(data);
    CHECK(ticks == 1);
    timer->cancel();
    CHECK(timer->call() == nullptr);
    auto stopped = node->create_wall_timer(10ms, [] {}, nullptr, false);
    CHECK(stopped->is_canceled());
  }

  rclcpp::shutdown();
  return conformance::finish();
}
