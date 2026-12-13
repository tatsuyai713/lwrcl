#include <gtest/gtest.h>
#include "transport/native.hpp"
#include <filesystem>
#include <thread>
#include <sys/wait.h>

namespace
{
using namespace lwrcl::native;
using namespace std::chrono_literals;

struct DomainDir
{
  std::string path = "/tmp/lwr-test-" + unique_id();
  ~DomainDir() { std::filesystem::remove_all(path); }
};

struct Echo
{
  using Request = std::string;
  using Response = std::string;
};

TEST(NativeIpc, ProcessFanOutAndRecovery)
{
  DomainDir dir;
  int ready[2];
  ASSERT_EQ(pipe(ready), 0);
  auto child = fork();
  ASSERT_GE(child, 0);
  if (child == 0)
  {
    close(ready[0]);
    alarm(5);
    try
    {
      Node sink(std::make_shared<Context>(dir.path));
      int seen = 0;
      sink.create_subscription<lwrcl::BufferHandle>("data", 1,
          [&](std::shared_ptr<const lwrcl::BufferHandle> bytes, const lwrcl::MessageInfo &info) {
            if (!info.from_intra_process && info.sequence_number == 1 &&
                bytes->kind() == lwrcl::BufferKind::SharedMemory && bytes->size() == 100000 &&
                bytes->data()[99999] == 42) ++seen;
          });
      sink.create_subscription<lwrcl::BufferHandle>("data", 1,
          [&](const lwrcl::BufferHandle &bytes) { if (bytes.data()[0] == 7) ++seen; });
      if (write(ready[1], "r", 1) != 1) _exit(2);
      for (int i = 0; i < 3 && seen < 2; ++i)
      {
        if (sink.wait_set().wait(1s).kind() == lwrcl::WaitResultKind::Ready) sink.spin_some();
      }
      // Simulate abrupt death without running destructors or unlinking sockets.
      _exit(seen == 2 ? 0 : 3);
    }
    catch (...) { _exit(4); }
  }
  close(ready[1]);
  char signal;
  ASSERT_EQ(read(ready[0], &signal, 1), 1);
  close(ready[0]);
  auto context = std::make_shared<Context>(dir.path);
  Node source(context), local(context);
  auto pub = source.create_publisher<lwrcl::BufferHandle>("data", 1);
  SharedLoan loan(100000);
  loan.data()[0] = 7;
  loan.data()[99999] = 42;
  auto bytes = loan.commit();
  local.create_subscription<lwrcl::BufferHandle>("data", 1,
      [&](const lwrcl::BufferHandle &value) { EXPECT_EQ(value.data(), bytes.data()); });
  EXPECT_EQ(pub->get_subscription_count(), 3);
  pub->publish(bytes);
  EXPECT_EQ(local.spin_some(), 1u);
  EXPECT_EQ(local.spin_some(), 0u);
  int status = 0;
  ASSERT_EQ(waitpid(child, &status, 0), child);
  ASSERT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0);
  pub->publish(bytes);
  EXPECT_EQ(pub->get_subscription_count(), 1);
  EXPECT_EQ(local.spin_some(), 1u);
}

TEST(NativeIpc, DiscoveryTracksEmptyGraphsAndReconnections)
{
  DomainDir dir;
  Node source(std::make_shared<Context>(dir.path));
  auto a = source.create_publisher<std::string>("a", 2);
  auto b = source.create_publisher<std::string>("b", 2);
  for (int i = 0; i < 8; ++i)
  {
    a->publish(std::string("no reader"));
    b->publish(std::string("no reader"));
    Node sink(std::make_shared<Context>(dir.path));
    int count = 0;
    sink.create_subscription<std::string>("a", 2, [&](const std::string &msg) {
      EXPECT_EQ(msg, "first");
      ++count;
    });
    sink.create_subscription<std::string>("b", 2, [&](const std::string &msg) {
      EXPECT_EQ(msg, "second");
      ++count;
    });
    a->publish(std::string("first"));
    b->publish(std::string("second"));
    EXPECT_EQ(sink.spin_some(), 2u);
    EXPECT_EQ(count, 2);
  }
}

TEST(NativeIpc, ConcurrentSendsShareDiscoverySnapshot)
{
  DomainDir dir;
  Node source(std::make_shared<Context>(dir.path));
  Node sink(std::make_shared<Context>(dir.path));
  auto pub = source.create_publisher<int>("shared", 4);
  std::vector<int> seen;
  sink.create_subscription<int>("shared", 4, [&](const int &i) { seen.push_back(i); });
  std::vector<std::thread> senders;
  for (int i = 0; i < 4; ++i)
    senders.emplace_back([pub, i] { pub->publish(i); });
  for (auto &thread : senders) thread.join();
  for (int i = 0; i < 4; ++i) ASSERT_EQ(sink.spin_some(), 1u);
  std::sort(seen.begin(), seen.end());
  EXPECT_EQ(seen, (std::vector<int>{0, 1, 2, 3}));
  EXPECT_EQ(pub->dropped_packets(), 0u);
}

TEST(NativeIpc, ReplacedDirectoryDoesNotLeaveCachedDestinations)
{
  DomainDir dir, moved;
  Domain publisher(dir.path);
  PeerCache cache;
  auto old = Domain(dir.path).listen("key");
  auto snapshot = publisher.destinations("key", cache);
  ASSERT_EQ(snapshot->size(), 1u);
  std::filesystem::rename(dir.path, moved.path);
  Domain next(dir.path);
  auto replacement = next.listen("key");
  const auto current = publisher.destinations("key", cache);
  ASSERT_EQ(current->size(), 1u);
  EXPECT_NE(current->front(), snapshot->front());
  replacement.reset();
  EXPECT_TRUE(publisher.destinations("key", cache)->empty());
}

TEST(NativeIpc, InlineBytesSurviveScratchReuseAndShortDatagrams)
{
  DomainDir dir;
  Domain sender(dir.path), sink(dir.path);
  auto receiver = sink.listen("bytes");
  auto paths = sender.peers("bytes");
  ASSERT_EQ(paths.size(), 1u);
  Packet out, in;
  std::string text(4096, 'A');
  Codec<std::string>::encode(out, text);
  ASSERT_EQ(sender.send(out, paths, Route::Datagram), 0u);
  ASSERT_TRUE(receiver->receive(in));
  auto retained = in.payload;
  Fd bad(datagram());
  auto dest = address(paths.front());
  ASSERT_EQ(sendto(bad.get(), "x", 1, 0, reinterpret_cast<sockaddr *>(&dest), sizeof(dest)), 1);
  EXPECT_THROW(receiver->receive(in), std::invalid_argument);
  text.assign(128, 'B');
  Codec<std::string>::encode(out, text);
  ASSERT_EQ(sender.send(out, paths, Route::Datagram), 0u);
  ASSERT_TRUE(receiver->receive(in));
  ASSERT_EQ(in.payload.size(), 128u);
  EXPECT_EQ(in.payload.data()[0], 'B');
  ASSERT_EQ(retained.size(), 4096u);
  EXPECT_EQ(retained.data()[0], 'A');
  EXPECT_EQ(retained.data()[4095], 'A');
}

TEST(NativeIpc, RpcAndExecutor)
{
  DomainDir dir;
  auto server = std::make_shared<Node>(std::make_shared<Context>(dir.path));
  auto caller = std::make_shared<Node>(std::make_shared<Context>(dir.path));
  auto client = caller->create_client<Echo>("echo");
  EXPECT_FALSE(client->wait_for_service(0s));
  server->create_service<Echo>("/echo", [](auto request, auto response) { *response = *request + "!"; });
  ASSERT_TRUE(client->wait_for_service(1s));
  Executor executor;
  executor.add_node(server);
  executor.add_node(caller);
  auto small = client->async_send_request(std::make_shared<std::string>("ok"));
  auto large = client->async_send_request(std::make_shared<std::string>(100000, 'a'));
  std::thread worker([&] { executor.spin(); });
  auto status = small.wait_for(2s);
  auto other = large.wait_for(2s);
  executor.cancel();
  worker.join();
  executor.remove_node(server);
  ASSERT_EQ(status, std::future_status::ready);
  ASSERT_EQ(other, std::future_status::ready);
  EXPECT_EQ(*small.get(), "ok!");
  EXPECT_EQ(large.get()->size(), 100001u);
  EXPECT_EQ(client->prune_pending_requests(), 0u);
}

TEST(NativeIpc, TopicPolicy)
{
  DomainDir dir;
  auto context = std::make_shared<Context>(dir.path);
  context->set_route("private", Route::Local);
  context->set_route("/small", Route::Datagram);
  auto second = std::make_shared<Context>(dir.path);
  second->set_route("mapped", Route::SharedMemory);
  Node source(context), remote(second);
  remote.create_subscription<int>("private", 1, [](int) { FAIL(); });
  auto hidden = source.create_publisher<int>("private", 1);
  EXPECT_EQ(hidden->get_subscription_count(), 0);
  hidden->publish(1);
  EXPECT_THROW(context->set_route("private", Route::Auto), std::logic_error);
  auto writer = source.create_publisher<std::string>("small", 1);
  remote.create_subscription<std::string>("small", 1, [](const auto &) {});
  EXPECT_THROW(writer->publish(std::string(50000, 'x')), std::length_error);
  EXPECT_EQ(remote.wait_set().wait(5ms).kind(), lwrcl::WaitResultKind::Timeout);
  auto mapped = remote.create_publisher<lwrcl::BufferHandle>("mapped", 1);
  source.create_subscription<lwrcl::BufferHandle>("mapped", 1, [](const lwrcl::BufferHandle &b) {
    EXPECT_EQ(b.kind(), lwrcl::BufferKind::SharedMemory);
    EXPECT_EQ(b.data()[0], 73);
  });
  mapped->publish(lwrcl::BufferHandle(std::make_shared<uint8_t>(73), 1));
  EXPECT_EQ(source.spin_some(), 1u);
}
} // namespace

TEST(NativeIpc, AutomaticRouteBoundaryAndObservedDelivery)
{
  using lwrcl::DeliveryPath;
  EXPECT_THROW(select_route(Route::SharedMemory, 0, 128, false), std::length_error);
  EXPECT_EQ(select_route(Route::Auto, 4096, 128, false), Route::Datagram);
  EXPECT_EQ(select_route(Route::Auto, 4097, 128, false), Route::SharedMemory);
  EXPECT_EQ(select_route(Route::Auto, 1, 128, true), Route::SharedMemory);
  EXPECT_EQ(select_route(Route::Auto, 4096, 30000, false), Route::SharedMemory);
  EXPECT_EQ(select_route(Route::Datagram, 8192, 128, true), Route::Datagram);
  DomainDir dir;
  auto graph = std::make_shared<Context>(dir.path);
  Node sender(graph), receiver(std::make_shared<Context>(dir.path));
  auto pub = sender.create_publisher<std::string>("boundary", 2);
  sender.create_subscription<std::string>("boundary", 2,
      [](auto, const lwrcl::MessageInfo &info) { EXPECT_EQ(info.delivery_path, DeliveryPath::InProcess); });
  std::vector<DeliveryPath> routes;
  receiver.create_subscription<std::string>("boundary", 2,
      [&](auto, const lwrcl::MessageInfo &info) { routes.push_back(info.delivery_path); });
  pub->publish(std::string(4096, 'a'));
  pub->publish(std::string(4097, 'b'));
  EXPECT_EQ(sender.spin_some() + sender.spin_some(), 2u);
  EXPECT_EQ(receiver.spin_some() + receiver.spin_some(), 2u);
  EXPECT_EQ(routes, (std::vector<DeliveryPath>{DeliveryPath::Uds, DeliveryPath::SharedMemory}));
}

TEST(NativeIpc, CoalescedWakeupsDrainBurstsAlongsideIpc)
{
  DomainDir dir;
  Node node(std::make_shared<Context>(dir.path)), peer(std::make_shared<Context>(dir.path));
  auto local = node.create_publisher<int>("burst", 8);
  auto remote = peer.create_publisher<int>("burst", 8);
  std::vector<int> seen;
  node.create_subscription<int>("burst", 8, [&](int v) { seen.push_back(v); });
  local->publish(1);
  local->publish(2);
  local->publish(3);
  bool local_only = false;
  auto dispatch = [&] {
    ASSERT_EQ(node.wait_set().wait(100ms, &local_only).kind(), lwrcl::WaitResultKind::Ready);
    ASSERT_EQ(node.dispatch(local_only), 1u);
  };
  dispatch();
  EXPECT_TRUE(local_only);
  remote->publish(4);
  dispatch();
  EXPECT_FALSE(local_only);
  dispatch();
  dispatch();
  EXPECT_EQ(seen, (std::vector<int>{1, 2, 3, 4}));
  EXPECT_EQ(node.spin_some(), 0u);
}

TEST(NativeIpc, SealedCopySurvivesProducerReuse)
{
  std::vector<uint8_t> pixels(307200, 42);
  auto view = sealed_copy(pixels.data(), pixels.size());
  ASSERT_EQ(view.kind(), lwrcl::BufferKind::SharedMemory);
  ASSERT_EQ(view.size(), pixels.size());
  auto flags = fcntl(view.descriptor(), F_GET_SEALS);
  ASSERT_GE(flags, 0);
  EXPECT_EQ(flags & seals, seals);
  pixels.assign(pixels.size(), 1);
  EXPECT_EQ(pwrite(view.descriptor(), pixels.data(), 1, 0), -1);
  EXPECT_EQ(ftruncate(view.descriptor(), 0), -1);
  EXPECT_EQ(view.data()[0], 42);
  EXPECT_EQ(view.data()[pixels.size() - 1], 42);
  EXPECT_THROW(sealed_copy(nullptr, 50), std::invalid_argument);
  EXPECT_THROW(sealed_copy(pixels.data(), 0), std::invalid_argument);
}

TEST(NativeIpc, SharedInlineStorageOutlivesReceiver)
{
  DomainDir dir;
  Domain sender(dir.path), sink(dir.path);
  auto receiver = sink.listen("alias");
  auto paths = sender.peers("alias");
  ASSERT_EQ(paths.size(), 1u);
  Packet out, in;
  std::string value(128, 'a');
  Codec<std::string>::encode(out, value);
  ASSERT_EQ(sender.send(out, paths, Route::Auto), 0u);
  ASSERT_TRUE(receiver->receive(in, true));
  EXPECT_EQ(reinterpret_cast<uintptr_t>(in.payload.data()) % alignof(uint32_t), 0u);
  auto first = in.payload;
  out.put<uint8_t>(11);
  out.put<uint8_t>(12);
  out.put<uint8_t>(13);
  value[0] = 'b';
  ASSERT_EQ(sender.send(out, paths, Route::Auto), 0u);
  ASSERT_TRUE(receiver->receive(in, true));
  receiver.reset();
  EXPECT_EQ(in.metadata, (Bytes{11, 12, 13}));
  EXPECT_EQ(reinterpret_cast<uintptr_t>(in.payload.data()) % alignof(uint32_t), 0u);
  EXPECT_EQ(first.data()[0], 'a');
  EXPECT_EQ(in.payload.data()[0], 'b');
}
