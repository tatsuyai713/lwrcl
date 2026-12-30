/**
 * @file test_service.cpp
 * @brief Test: Service Server + Client request/response
 *
 * Covers: create_service, create_client, async_send_request,
 *         wait_for_service, spin_until_future_complete
 */
#include <gtest/gtest.h>
#include <array>
#include <atomic>
#include <chrono>
#include <cstring>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/srv/set_camera_info.hpp"

using namespace std::chrono_literals;

class ServiceTest : public ::testing::Test {
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

TEST_F(ServiceTest, ServiceRequestResponse) {
#if defined(LWRCL_BACKEND_ADAPTIVE_AUTOSAR)
  const std::string unique_suffix = "adaptive_autosar";
  const std::string service_name = "test_camera_service";
#else
  const auto unique_suffix = std::to_string(
      std::chrono::steady_clock::now().time_since_epoch().count());
  const auto service_name = "test_camera_service_" + unique_suffix;
#endif

  // Server node
  auto server_node = rclcpp::Node::make_shared("test_server_" + unique_suffix);
  std::atomic<bool> request_received{false};
  auto server = server_node->create_service<sensor_msgs::srv::SetCameraInfo>(
      service_name,
      [&](const std::shared_ptr<sensor_msgs::srv::SetCameraInfo::Request>,
          std::shared_ptr<sensor_msgs::srv::SetCameraInfo::Response> response) {
        request_received.store(true);
        response->success = true;
        response->status_message = "OK";
      });

  // Client node
  auto client_node = rclcpp::Node::make_shared("test_client_" + unique_suffix);
  auto client = client_node->create_client<sensor_msgs::srv::SetCameraInfo>(service_name);

  bool service_found = client->wait_for_service(15s);
  ASSERT_TRUE(service_found) << "Service server not discovered within timeout";

  auto request = std::make_shared<sensor_msgs::srv::SetCameraInfo::Request>();
  auto future = client->async_send_request(request);

  auto ret = rclcpp::spin_until_future_complete(client_node, future, 20s);
  ASSERT_EQ(ret, rclcpp::FutureReturnCode::SUCCESS);

  auto response = future.get();
  ASSERT_NE(response, nullptr);
  EXPECT_TRUE(response->success);
  EXPECT_EQ(response->status_message, "OK");

  client_node->stop_spin();
  server_node->stop_spin();
  client.reset();
  server.reset();
  rclcpp::shutdown();

  EXPECT_TRUE(request_received.load());
}

#if defined(LWRCL_BACKEND_FASTDDS)
TEST_F(ServiceTest, FastDdsRoutesDeferredRepliesByWriterAndSequence) {
  using Camera = sensor_msgs::srv::SetCameraInfo;
  const auto name = "camera_routing_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
  auto server_node = rclcpp::Node::make_shared("routing_server");
  auto node_a = rclcpp::Node::make_shared("routing_client_a");
  auto node_b = rclcpp::Node::make_shared("routing_client_b");
  auto headers = std::make_shared<std::array<std::promise<rmw_request_id_t>, 3>>();
  auto server = server_node->create_service<Camera>(
      name, [headers, index = size_t{0}](std::shared_ptr<rmw_request_id_t> header,
                                         std::shared_ptr<Camera::Request>) mutable {
        headers->at(index++).set_value(*header);
      });
  auto a = node_a->create_client<Camera>(name);
  auto b = node_b->create_client<Camera>(name);
  ASSERT_TRUE(a->wait_for_service(15s));
  ASSERT_TRUE(b->wait_for_service(15s));

  // Observe each arrival before sending the next request. DDS does not order different writers.
  auto h1 = headers->at(0).get_future();
  auto h2 = headers->at(1).get_future();
  auto h3 = headers->at(2).get_future();
  auto first = a->async_send_request(std::make_shared<Camera::Request>());
  ASSERT_EQ(h1.wait_for(5s), std::future_status::ready);
  const auto a1 = h1.get();
  auto other = b->async_send_request(std::make_shared<Camera::Request>());
  ASSERT_EQ(h2.wait_for(5s), std::future_status::ready);
  const auto b1 = h2.get();
  EXPECT_NE(std::memcmp(a1.writer_guid, b1.writer_guid, sizeof(a1.writer_guid)), 0);
  EXPECT_GT(a1.sequence_number, 0);
  EXPECT_EQ(a1.sequence_number, b1.sequence_number);

  Camera::Response response;
  response.status_message = "B1";
  server->send_response(b1, response);
  EXPECT_THROW(server->send_response(b1, response), std::runtime_error);
  ASSERT_EQ(other.wait_for(5s), std::future_status::ready);
  EXPECT_EQ(other.get()->status_message, "B1");
  EXPECT_EQ(first.wait_for(0s), std::future_status::timeout);

  auto second = a->async_send_request(std::make_shared<Camera::Request>());
  ASSERT_EQ(h3.wait_for(5s), std::future_status::ready);
  const auto a2 = h3.get();
  EXPECT_EQ(std::memcmp(a1.writer_guid, a2.writer_guid, sizeof(a1.writer_guid)), 0);
  EXPECT_GT(a2.sequence_number, a1.sequence_number);
  response.status_message = "A2";
  server->send_response(a2, response);
  ASSERT_EQ(second.wait_for(5s), std::future_status::ready);
  EXPECT_EQ(second.get()->status_message, "A2");
  EXPECT_EQ(first.wait_for(0s), std::future_status::timeout);
  response.status_message = "A1";
  server->send_response(a1, response);
  ASSERT_EQ(first.wait_for(5s), std::future_status::ready);
  EXPECT_EQ(first.get()->status_message, "A1");
}

TEST_F(ServiceTest, FastDdsDeferredExceptionDoesNotBlockNextReply) {
  using Camera = sensor_msgs::srv::SetCameraInfo;
  const auto name = "camera_exception_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
  auto server_node = rclcpp::Node::make_shared("exception_server");
  auto client_node = rclcpp::Node::make_shared("exception_client");
  auto failed = std::make_shared<std::promise<rmw_request_id_t>>();
  auto next = std::make_shared<std::promise<rmw_request_id_t>>();
  auto first_header = failed->get_future();
  auto second_header = next->get_future();
  auto server = server_node->create_service<Camera>(
      name, [failed, next, first = true](std::shared_ptr<rmw_request_id_t> header,
                                         std::shared_ptr<Camera::Request>) mutable {
        if (first) {
          first = false;
          failed->set_value(*header);
          throw std::runtime_error("intentional deferred callback failure");
        }
        next->set_value(*header);
      });
  auto client = client_node->create_client<Camera>(name);
  ASSERT_TRUE(client->wait_for_service(15s));
  auto unanswered = client->async_send_request(std::make_shared<Camera::Request>());
  ASSERT_EQ(first_header.wait_for(5s), std::future_status::ready);
  auto answered = client->async_send_request(std::make_shared<Camera::Request>());
  ASSERT_EQ(second_header.wait_for(5s), std::future_status::ready);
  Camera::Response response;
  response.status_message = "recovered";
  EXPECT_THROW(server->send_response(first_header.get(), response), std::runtime_error);
  server->send_response(second_header.get(), response);
  ASSERT_EQ(answered.wait_for(5s), std::future_status::ready);
  EXPECT_EQ(answered.get()->status_message, "recovered");
  EXPECT_EQ(unanswered.wait_for(0s), std::future_status::timeout);
  EXPECT_EQ(client->prune_pending_requests(), 1u);
  EXPECT_EQ(client->prune_pending_requests(), 0u);
  EXPECT_EQ(unanswered.wait_for(0s), std::future_status::ready);
  EXPECT_THROW((void)unanswered.get(), std::future_error);
}

TEST_F(ServiceTest, FastDdsImmediateCallbackReceivesRequestIdentity) {
  using Camera = sensor_msgs::srv::SetCameraInfo;
  const auto name = "camera_header_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
  auto server_node = rclcpp::Node::make_shared("header_server");
  auto client_node = rclcpp::Node::make_shared("header_client");
  auto server = server_node->create_service<Camera>(
      name, [](std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<Camera::Request>,
               std::shared_ptr<Camera::Response> response) {
        const rmw_request_id_t empty{};
        response->success = header && header->sequence_number > 0 &&
            std::memcmp(header->writer_guid, empty.writer_guid, sizeof(empty.writer_guid)) != 0;
      });
  auto client = client_node->create_client<Camera>(name);
  ASSERT_TRUE(client->wait_for_service(15s));
  auto future = client->async_send_request(std::make_shared<Camera::Request>());
  ASSERT_EQ(future.wait_for(5s), std::future_status::ready);
  EXPECT_TRUE(future.get()->success);
}
#endif

#if defined(LWRCL_BACKEND_CYCLONEDDS) || defined(LWRCL_BACKEND_FASTDDS)
TEST_F(ServiceTest, ServiceSurvivesShutdownInsideRequestCallback) {
  using Camera = sensor_msgs::srv::SetCameraInfo;
  auto server_node = rclcpp::Node::make_shared("self_shutdown_server");
  auto client_node = rclcpp::Node::make_shared("self_shutdown_client");
  auto done = std::make_shared<std::promise<bool>>();
  auto result = done->get_future();
  auto observer = std::make_shared<std::weak_ptr<lwrcl::Service<Camera>>>();
  auto server = server_node->create_service<Camera>(
      "self_shutdown_camera",
      [owner = std::weak_ptr<rclcpp::Node>(server_node), observer, done](
          std::shared_ptr<Camera::Request>, std::shared_ptr<Camera::Response>) {
        auto node = owner.lock();
        if (!node) return;
        node->shutdown();
        done->set_value(!observer->expired());
      });
  *observer = server;
  server.reset();
  auto client = client_node->create_client<Camera>("self_shutdown_camera");
  ASSERT_TRUE(client->wait_for_service(3s));
  auto future = client->async_send_request(std::make_shared<Camera::Request>());
  ASSERT_EQ(result.wait_for(3s), std::future_status::ready);
  EXPECT_TRUE(result.get());
  client_node->shutdown();
}
#endif
