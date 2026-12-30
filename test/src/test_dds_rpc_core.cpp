// Exercise DDS transports without SampleIdentity on machines without an SDK.
#include <gtest/gtest.h>
#include <deque>
#include <map>
#include <mutex>
#include <thread>
#include <vector>
#include "core/dds_rpc.hpp"
#include "core/future.hpp"
#include "core/response_promise.hpp"
#include "core/service_bases.hpp"
#include "qos.hpp"

namespace lwrcl
{
bool ok();

struct Echo
{
  struct Request { int value{}; };
  struct Response { int value{}; };
};

template<class T>
struct Subscription
{
  using Callback = std::function<void(std::shared_ptr<T>)>;
  inline static Callback receive;
  Subscription(int, const std::string &, const QoS &, Callback cb, std::shared_ptr<std::mutex>)
  {
    receive = std::move(cb);
  }
  void stop() { receive = {}; }
  int get_publisher_count() const { return 1; }
};

template<class T>
struct Publisher
{
  Publisher(int, const std::string &, const QoS &) {}
  // Simulate the transport accepting a write. Tests explicitly deliver samples.
  inline static std::vector<int> writes;
  void publish(const T &message) { writes.push_back(message.value); }
  void publish(const std::shared_ptr<T> &message) { publish(*message); }
  int get_subscriber_count() const { return 1; }
};

#include "core/dds_service.inc"
#include "core/dds_client.inc"

TEST(DdsRpcCore, UncorrelatedTransportPreservesFifo)
{
  using namespace std::chrono_literals;
  using Request = Echo::Request;
  using Response = Echo::Response;
  Publisher<Response>::writes.clear();
  std::vector<rmw_request_id_t> ids;
  auto server = Service<Echo>::create(0, "echo",
      [&](std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<Request>) {
        ids.push_back(*header);
      }, nullptr);
  auto client = Client<Echo>::create(0, "echo", nullptr);
  ASSERT_TRUE(client->wait_for_service(0ns));
  auto first = client->async_send_request(std::make_shared<Request>());
  auto second = client->async_send_request(std::make_shared<Request>());
  Subscription<Request>::receive(std::make_shared<Request>());
  Subscription<Request>::receive(std::make_shared<Request>());
  ASSERT_EQ(ids.size(), 2u);
  server->send_response(ids[1], Response{2});
  EXPECT_TRUE(Publisher<Response>::writes.empty());
  server->send_response(ids[0], Response{1});
  EXPECT_EQ(Publisher<Response>::writes, (std::vector<int>{1, 2}));
  EXPECT_THROW(server->send_response(ids[1], Response{2}), std::runtime_error);
  for (int value : Publisher<Response>::writes)
    Subscription<Response>::receive(std::make_shared<Response>(Response{value}));
  ASSERT_EQ(first.wait_for(0ns), std::future_status::ready);
  ASSERT_EQ(second.wait_for(0ns), std::future_status::ready);
  EXPECT_EQ(first.get()->value, 1);
  EXPECT_EQ(second.get()->value, 2);
  auto abandoned = client->async_send_request(std::make_shared<Request>());
  client->stop();
  EXPECT_THROW((void)abandoned.get(), std::runtime_error);
  EXPECT_FALSE(client->service_is_ready());
}
} // namespace lwrcl
