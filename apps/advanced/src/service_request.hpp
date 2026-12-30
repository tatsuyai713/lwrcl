#pragma once

#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <optional>
#include <utility>

#include "rclcpp/rclcpp.hpp"

namespace pipeline
{
  // Check completion on the default callback group without blocking the executor
  // that delivers the reply. Each example issues at most one request at a time.
  template<class Service>
  class ServiceRequest
  {
    using Client = rclcpp::Client<Service>;
    using Request = std::shared_ptr<typename Service::Request>;
    using Response = std::shared_ptr<typename Service::Response>;
    using Future = decltype(std::declval<Client &>().async_send_request(std::declval<Request>()));

  public:
    ServiceRequest(rclcpp::Node &node, const std::string &service)
      : client_(node.create_client<Service>(service)),
        timer_(node.create_wall_timer(std::chrono::milliseconds(50), [this] { check(); }, nullptr, false)),
        logger_(node.get_logger())
    {}

    void send(Request request, std::function<void(Response)> receive)
    {
      if (pending_) return;
      if (!client_->service_is_ready()) {
        RCLCPP_WARN(logger_, "Service is unavailable");
        return;
      }
      receive_ = std::move(receive);
      pending_.emplace(client_->async_send_request(std::move(request)));
      deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(5);
      timer_->reset();
    }

  private:
    // Only backends with request IDs expose remove_pending_request.
    template<class C>
    static auto remove(C &client, Future &future, int) -> decltype(client.remove_pending_request(future), void())
    {
      client.remove_pending_request(future);
    }
    static void remove(Client &, Future &, ...) {}

    void check()
    {
      if (!pending_) return;
      const bool ready = pending_->wait_for(std::chrono::seconds(0)) == std::future_status::ready;
      if (!ready && std::chrono::steady_clock::now() < deadline_) return;
      timer_->cancel();
      auto future = std::move(*pending_);
      pending_.reset();
      if (!ready) {
        remove(*client_, future, 0);
        RCLCPP_ERROR(logger_, "Service request timed out");
        return;
      }
      try {
        receive_(future.get());
      } catch (const std::exception &error) {
        RCLCPP_ERROR(logger_, "Service request failed: %s", error.what());
      }
    }

    std::shared_ptr<Client> client_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Logger logger_;
    std::optional<Future> pending_;
    std::chrono::steady_clock::time_point deadline_;
    std::function<void(Response)> receive_;
  };
}
