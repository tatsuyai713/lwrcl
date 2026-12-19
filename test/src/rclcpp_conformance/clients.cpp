// rclcpp::Client request futures: async_send_request returning FutureAndRequestId /
// SharedFutureAndRequestId / SharedFutureWithRequestAndRequestId, remove_pending_request,
// prune_pending_requests, prune_requests_older_than, get_service_name, and the futures with
// spin_until_future_complete (free function and executor).
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "conformance.hpp"
#include "std_srvs/srv/set_bool.hpp"

using namespace std::chrono_literals;
using SetBool = std_srvs::srv::SetBool;

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  const std::string suffix = conformance::unique_suffix();
  auto node = std::make_shared<rclcpp::Node>("clients_" + suffix);

  const std::string name = "/clients_echo_" + suffix;
  auto service = node->create_service<SetBool>(
      name, [](const std::shared_ptr<SetBool::Request> request, std::shared_ptr<SetBool::Response> response) {
        response->success = request->data;
        response->message = request->data ? "on" : "off";
      });
  auto client = node->create_client<SetBool>(name);
  CHECK(client->wait_for_service(5s));
  CHECK(std::string(client->get_service_name()) == name);

  conformance::section("FutureAndRequestId");
  {
    auto request = std::make_shared<SetBool::Request>();
    request->data = true;
    auto first = client->async_send_request(request);
    auto second = client->async_send_request(request);
    CHECK(second.request_id != first.request_id);
    CHECK(first.valid());
    CHECK(rclcpp::spin_until_future_complete(node, first, 5s) == rclcpp::FutureReturnCode::SUCCESS);
    CHECK(first.wait_for(0s) == std::future_status::ready);
    auto response = first.get();
    CHECK(response && response->success && response->message == "on");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    CHECK(executor.spin_until_future_complete(second, 5s) == rclcpp::FutureReturnCode::SUCCESS);
    rclcpp::Client<SetBool>::SharedFuture shared = second.future.share();
    CHECK(shared.get()->message == "on");
    auto third = client->async_send_request(request);
    CHECK(executor.spin_until_future_complete(third.future, 5s) == rclcpp::FutureReturnCode::SUCCESS);
    executor.remove_node(node);
  }

  conformance::section("callback forms");
  {
    auto request = std::make_shared<SetBool::Request>();
    request->data = false;
    std::atomic<bool> called{false};
    std::string message;
    std::mutex mutex;
    rclcpp::Client<SetBool>::SharedFutureAndRequestId with_callback = client->async_send_request(
        request, [&](rclcpp::Client<SetBool>::SharedFuture future) {
          std::lock_guard<std::mutex> lock(mutex);
          message = future.get()->message;
          called = true;
        });
    CHECK(with_callback.request_id >= 0);
    CHECK(conformance::spin_until(node, [&] { return called.load(); }, 5000ms));
    {
      std::lock_guard<std::mutex> lock(mutex);
      CHECK(message == "off");
    }
    CHECK(with_callback.future.get()->message == "off");

    std::atomic<bool> pair_called{false};
    bool pair_ok = false;
    rclcpp::Client<SetBool>::SharedFutureWithRequestAndRequestId with_request = client->async_send_request(
        request, [&](rclcpp::Client<SetBool>::SharedFutureWithRequest future) {
          auto result = future.get();
          std::lock_guard<std::mutex> lock(mutex);
          pair_ok = result.first == request && result.second && result.second->message == "off";
          pair_called = true;
        });
    CHECK(conformance::spin_until(node, [&] { return pair_called.load(); }, 5000ms));
    {
      std::lock_guard<std::mutex> lock(mutex);
      CHECK(pair_ok);
    }
    CHECK(with_request.future.get().first == request);
  }

  conformance::section("pending requests");
  {
    // A deferred-response service that never answers keeps requests pending.
    const std::string silent_name = "/clients_silent_" + suffix;
    std::atomic<int> taken{0};
    auto silent = node->create_service<SetBool>(
        silent_name, [&](std::shared_ptr<rmw_request_id_t>, std::shared_ptr<SetBool::Request>) { ++taken; });
    auto silent_client = node->create_client<SetBool>(silent_name);
    CHECK(silent_client->wait_for_service(5s));
    auto request = std::make_shared<SetBool::Request>();
    auto a = silent_client->async_send_request(request);
    auto b = silent_client->async_send_request(request, [](rclcpp::Client<SetBool>::SharedFuture) {});
    auto c = silent_client->async_send_request(request);
    CHECK(conformance::spin_until(node, [&] { return taken.load() == 3; }, 5000ms));
    CHECK(silent_client->remove_pending_request(a));
    CHECK(!silent_client->remove_pending_request(a.request_id));
    CHECK(silent_client->remove_pending_request(b));
    std::vector<int64_t> pruned;
    CHECK(silent_client->prune_requests_older_than(std::chrono::system_clock::now() - 1h, &pruned) == 0u);
    CHECK(silent_client->prune_requests_older_than(std::chrono::system_clock::now() + 1h, &pruned) == 1u);
    CHECK(pruned.size() == 1u && pruned[0] == c.request_id);
    auto d = silent_client->async_send_request(request);
    auto e = silent_client->async_send_request(request);
    CHECK(d.request_id != e.request_id);
    CHECK(silent_client->prune_pending_requests() == 2u);
    CHECK(silent_client->prune_pending_requests() == 0u);
  }

  rclcpp::shutdown();
  return conformance::finish();
}
