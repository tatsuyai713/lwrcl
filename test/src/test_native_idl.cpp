#include <gtest/gtest.h>
#include "fixedsized_msgs/msg/fixed_image360p_yuy2.hpp"
#include "fixedsized_msgs/msg/fixed_image_vga_mono8.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "transport/idl.hpp"
#include "transport/inprocess.hpp"
#include "transport/route_config.hpp"
#include "sensor_msgs/srv/set_camera_info.hpp"
#include <sys/wait.h>
#include <filesystem>

namespace
{
using namespace lwrcl::inprocess;
using Fixed = fixedsized_msgs::msg::FixedImageVgaMono8;
using Image = sensor_msgs::msg::Image;
struct Directory
{
  std::string path = "/tmp/lwr-idl-" + lwrcl::native::unique_id();
  ~Directory() { std::filesystem::remove_all(path); }
};

TEST(NativeIdl, FixedImage360pYuy2Loan)
{
  using Frame = fixedsized_msgs::msg::FixedImage360pYuy2;
  Directory dir;
  Node source(std::make_shared<Context>(dir.path)), sink(std::make_shared<Context>(dir.path));
  auto pub = source.create_publisher<Frame>("camera/image_yuy2", 1);
  Frame::ConstSharedPtr received;
  sink.create_subscription<Frame>("camera/image_yuy2", 1,
      [&](Frame::ConstSharedPtr msg, const lwrcl::MessageInfo &info) {
        EXPECT_EQ(info.delivery_path, lwrcl::DeliveryPath::SharedMemory);
        received = msg;
      });
  ASSERT_TRUE(pub->can_loan_messages());
  auto loan = pub->borrow_loaned_message();
  ASSERT_TRUE(loan.is_loaned());
  loan->width = 640;
  loan->height = 360;
  loan->step = 1280;
  ASSERT_EQ(loan->data.size(), loan->step * loan->height);
  loan->data.front() = 17;
  loan->data.back() = 233;
  pub->publish(std::move(loan));
  EXPECT_EQ(sink.spin_some(), 1u);
  ASSERT_TRUE(received);
  EXPECT_EQ(received->data.front(), 17);
  EXPECT_EQ(received->data.back(), 233);
}

TEST(NativeIdl, GeneratedImages)
{
  Directory dir;
  auto graph = std::make_shared<Context>(dir.path);
  Node source(graph), local(graph), remote(std::make_shared<Context>(dir.path));
  auto pub = source.create_publisher<Fixed>("frames", 1);
  Fixed::ConstSharedPtr received, direct;
  remote.create_subscription<Fixed>("frames", 1, [&](Fixed::ConstSharedPtr msg) { received = msg; });
  local.create_subscription<Fixed>("frames", 1, [&](Fixed::ConstSharedPtr msg) { direct = msg; });
  ASSERT_EQ(pub->get_subscription_count(), 2);
#if defined(LWRCL_BACKEND_CYCLONEDDS) || defined(LWRCL_NATIVE_RUNTIME)
  ASSERT_TRUE(pub->can_loan_messages());
  auto loan = pub->borrow_loaned_message();
  loan->width = 640;
  loan->height = 480;
  loan->step = 640;
  loan->data.back() = 42;
  pub->publish(std::move(loan));
  EXPECT_THROW(loan.get(), std::logic_error);
  EXPECT_EQ(remote.spin_some(), 1u);
  EXPECT_EQ(local.spin_some(), 1u);
  ASSERT_TRUE(received && direct);
  EXPECT_EQ(received->data.back(), 42);
  EXPECT_EQ(received->width, 640u);
  EXPECT_EQ(direct->data.back(), 42);
  EXPECT_EQ(local.spin_some(), 0u);
#endif
  auto fixed = std::make_unique<Fixed>();
  fixed->data.back() = 7;
  pub->publish(std::move(fixed));
  ASSERT_EQ(remote.spin_some(), 1u);
  ASSERT_TRUE(received);
  EXPECT_EQ(received->data.back(), 7);
  const auto retained = received;
  fixed = std::make_unique<Fixed>();
  fixed->data.back() = 99;
  pub->publish(std::move(fixed));
  ASSERT_EQ(remote.spin_some(), 1u);
  EXPECT_EQ(received->data.back(), 99);
  EXPECT_EQ(retained->data.back(), 7);
  auto variable = source.create_publisher<Image>("frames", 1);
  EXPECT_FALSE(variable->can_loan_messages());
  Image::ConstSharedPtr image;
  remote.create_subscription<Image>("frames", 1, [&](Image::ConstSharedPtr msg) { image = msg; });
  auto msg = std::make_unique<Image>();
  msg->header.frame_id = "optical";
  msg->data.resize(100000, 17);
  variable->publish(std::move(msg));
  ASSERT_EQ(remote.spin_some(), 1u);
  ASSERT_TRUE(image);
  EXPECT_EQ(image->data.back(), 17);
  EXPECT_EQ(image->header.frame_id, "optical");
}
} // namespace

#if defined(LWRCL_BACKEND_CYCLONEDDS) || defined(LWRCL_NATIVE_RUNTIME)
TEST(NativeIdl, FixedLoanBetweenProcesses)
{
  Directory dir;
  int sync[2];
  ASSERT_EQ(pipe(sync), 0);
  auto child = fork();
  ASSERT_GE(child, 0);
  if (!child)
  {
    close(sync[0]);
    alarm(5);
    try
    {
      lwrcl::native::Node node(std::make_shared<Context>(dir.path));
      Fixed::ConstSharedPtr received;
      node.create_subscription<Fixed>("camera", 1,
          [&](Fixed::ConstSharedPtr msg) { received = msg; });
      if (write(sync[1], "r", 1) != 1) _exit(2);
      node.wait_set().wait(std::chrono::seconds(2));
      node.spin_some();
      _exit(received && received->width == 640 && received->data.back() == 123 ? 0 : 3);
    }
    catch (...) { _exit(4); }
  }
  close(sync[1]);
  char ready;
  ASSERT_EQ(read(sync[0], &ready, 1), 1);
  close(sync[0]);
  lwrcl::native::Node node(std::make_shared<Context>(dir.path));
  auto pub = node.create_publisher<Fixed>("camera", 1);
  auto loan = pub->borrow_loaned_message();
  loan->width = 640;
  loan->height = 480;
  loan->step = 640;
  loan->data.back() = 123;
  pub->publish(std::move(loan));
  int status = 0;
  ASSERT_EQ(waitpid(child, &status, 0), child);
  ASSERT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0);
}
#endif

#ifdef LWRCL_NATIVE_RUNTIME
#if defined(__has_builtin)
#if __has_builtin(__builtin_clear_padding)
TEST(NativeIdl, OrdinaryFixedCopyUsesImmutableLoanFormat)
{
  using namespace lwrcl::native;
  auto value = std::make_unique<Fixed>();
  value->width = 640;
  value->data.front() = 9;
  value->data.back() = 17;
  Packet packet;
  ASSERT_TRUE(Codec<Fixed>::encode_mapped(packet, *value));
  auto view = mapped_sample<Fixed>(packet.payload);
  value->data.back() = 30;
  packet.payload = {};
  EXPECT_EQ(view->width, 640u);
  EXPECT_EQ(view->data.front(), 9);
  EXPECT_EQ(view->data.back(), 17);
}
#endif
#endif

TEST(NativeIdl, InlineCdrHandlesAllTopicAlignments)
{
  Directory dir;
  Node source(std::make_shared<Context>(dir.path));
  Node sink(std::make_shared<Context>(dir.path));
  std::vector<Image::ConstSharedPtr> received;
  for (size_t n = 1; n <= 4; ++n)
  {
    const std::string topic(n, 'x');
    auto writer = source.create_publisher<Image>(topic, 2);
    sink.create_subscription<Image>(topic, 2,
        [&](Image::ConstSharedPtr image, const lwrcl::MessageInfo &info) {
          EXPECT_EQ(info.delivery_path, lwrcl::DeliveryPath::Uds);
          received.push_back(std::move(image));
        });
    for (uint32_t width : {12u, 256u})
    {
      auto image = std::make_unique<Image>();
      image->header.frame_id = topic;
      image->encoding = "mono8";
      image->width = image->step = width;
      image->height = 1;
      image->data.assign(width, static_cast<uint8_t>(n));
      writer->publish(std::move(image));
    }
    ASSERT_EQ(sink.spin_some(), 1u);
    ASSERT_EQ(sink.spin_some(), 1u);
  }
  ASSERT_EQ(received.size(), 8u);
  for (size_t i = 0; i < received.size(); ++i)
  {
    const auto &msg = *received[i];
    EXPECT_EQ(msg.header.frame_id, std::string(i / 2 + 1, 'x'));
    EXPECT_EQ(msg.width, i % 2 ? 256u : 12u);
    EXPECT_EQ(msg.data, std::vector<uint8_t>(msg.width, i / 2 + 1));
  }
}

TEST(NativeIdl, EncapsulatedCdrIsIdenticalAcrossRoutes)
{
  using namespace lwrcl::native;
  Image value;
  value.header.frame_id = "sensor";
  value.encoding = "mono8";
  value.data.resize(8192, 0xab);
  Packet uds, shm;
  uds.route = Route::Datagram;
  shm.route = Route::Auto;
  Codec<Image>::encode(uds, value);
  Codec<Image>::encode(shm, value);
  ASSERT_EQ(uds.payload.kind(), lwrcl::BufferKind::Host);
  ASSERT_EQ(shm.payload.kind(), lwrcl::BufferKind::SharedMemory);
  const int flags = fcntl(shm.payload.descriptor(), F_GET_SEALS);
  ASSERT_GE(flags, 0);
  EXPECT_EQ(flags & seals, seals);
  ASSERT_EQ(uds.payload.size(), shm.payload.size());
  EXPECT_EQ(std::memcmp(uds.payload.data(), shm.payload.data(), shm.payload.size()), 0);
  Reader reader(shm.metadata);
  const auto decoded = Codec<Image>::decode(reader, shm.payload);
  EXPECT_EQ(decoded->header.frame_id, value.header.frame_id);
  EXPECT_EQ(decoded->data, value.data);
  value.data.resize(50000);
  EXPECT_THROW(Codec<Image>::encode(uds, value), std::length_error);
}
#endif

TEST(NativeIdl, GeneratedServiceAndRoutes)
{
  Directory dir;
  auto config = YAML::Load("lwrcl:\n  ipc_directory: " + dir.path +
                           "\n  topics:\n    camera: {transport: inprocess}");
  auto graph = lwrcl::native::context_from_yaml(config);
  EXPECT_EQ(graph->route("/camera"), lwrcl::native::Route::Local);
  config["lwrcl"]["topics"]["camera"]["transport"] = "unknown";
  EXPECT_THROW(lwrcl::native::context_from_yaml(config), std::invalid_argument);
  config["lwrcl"]["topics"]["camera"]["transport"] = "dds";
  EXPECT_THROW(lwrcl::native::context_from_yaml(config), std::invalid_argument);
  config["lwrcl"]["topics"]["camera"]["transport"] = "shm";
  config["lwrcl"]["topics"]["camera"]["fallback"] = "uds";
  EXPECT_THROW(lwrcl::native::context_from_yaml(config), std::invalid_argument);
  config["lwrcl"]["topics"]["camera"].remove("fallback");
  config["lwrcl"]["fallback"] = "dds";
  EXPECT_THROW(lwrcl::native::context_from_yaml(config), std::invalid_argument);
  using Service = sensor_msgs::srv::SetCameraInfo;
  lwrcl::native::Node server(graph), client(std::make_shared<Context>(dir.path));
  server.create_service<Service>("info", [](auto request, auto reply) {
    reply->success = request->camera_info.width == 640;
    reply->status_message = "done";
  });
  auto caller = client.create_client<Service>("info");
  auto request = std::make_shared<Service::Request>();
  request->camera_info.width = 640;
  auto future = caller->async_send_request(request);
  EXPECT_EQ(server.spin_some(), 1u);
  EXPECT_EQ(client.spin_some(), 1u);
  ASSERT_EQ(future.wait_for(std::chrono::seconds(0)), std::future_status::ready);
  // As in rclcpp, the FutureAndRequestId wraps a std::future: get() may be called once.
  const auto reply = future.get();
  EXPECT_TRUE(reply->success);
  EXPECT_EQ(reply->status_message, "done");
}
