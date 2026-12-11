// lwrcl native sample: a ROS 2 style talker + listener written only in C++,
// running as an Android NativeActivity. The same code builds against the
// zenoh and the Fast DDS backends of lwrcl (see gradle.properties).
//
// Output goes to logcat:  adb logcat -s talker listener lwrcl-android lwrcl-stderr
#include <android/log.h>
#include <android_native_app_glue.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "android_platform.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

namespace
{

class Talker : public rclcpp::Node
{
public:
  Talker() : Node("talker")
  {
    publisher_ = create_publisher<std_msgs::msg::String>("chatter", rclcpp::QoS(10));
    timer_ = create_wall_timer(1s, [this]() {
      std_msgs::msg::String message;
      message.data = "Hello from Android: " + std::to_string(count_++);
      RCLCPP_INFO(get_logger(), "Publishing: '%s'", message.data.c_str());
      publisher_->publish(message);
    });
  }

private:
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  size_t count_ = 0;
};

class Listener : public rclcpp::Node
{
public:
  Listener() : Node("listener")
  {
    subscription_ = create_subscription<std_msgs::msg::String>(
        "chatter", rclcpp::QoS(10), [this](std_msgs::msg::String::SharedPtr msg) {
          RCLCPP_INFO(get_logger(), "I heard: '%s'", msg->data.c_str());
        });
  }

private:
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
};

// Owns the ROS graph and the spinning thread.
class LwrclApp
{
public:
  void start()
  {
    if (spin_thread_.joinable())
    {
      return;
    }
    char arg0[] = "lwrcl_native_sample";
    char *argv[] = {arg0, nullptr};
    rclcpp::init(1, argv);

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    talker_ = std::make_shared<Talker>();
    listener_ = std::make_shared<Listener>();
    executor_->add_node(talker_);
    executor_->add_node(listener_);
    spin_thread_ = std::thread([this]() { executor_->spin(); });
    __android_log_print(ANDROID_LOG_INFO, "lwrcl-android", "lwrcl started");
  }

  void stop()
  {
    if (!spin_thread_.joinable())
    {
      return;
    }
    executor_->cancel();
    rclcpp::shutdown();
    spin_thread_.join();
    executor_.reset();
    talker_.reset();
    listener_.reset();
    __android_log_print(ANDROID_LOG_INFO, "lwrcl-android", "lwrcl stopped");
  }

private:
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::shared_ptr<Talker> talker_;
  std::shared_ptr<Listener> listener_;
  std::thread spin_thread_;
};

}  // namespace

void android_main(struct android_app *app)
{
  lwrcl_android::redirect_stderr_to_logcat();
  lwrcl_android::configure_environment(app->activity);
  lwrcl_android::MulticastLock multicast_lock(app->activity);

  LwrclApp lwrcl_app;
  try
  {
    lwrcl_app.start();
  }
  catch (const std::exception &e)
  {
    __android_log_print(ANDROID_LOG_ERROR, "lwrcl-android", "Failed to start lwrcl: %s", e.what());
  }

  // Standard native_app_glue event loop; lwrcl spins on its own thread.
  while (!app->destroyRequested)
  {
    android_poll_source *source = nullptr;
    int events = 0;
    const int ident = ALooper_pollOnce(-1, nullptr, &events, reinterpret_cast<void **>(&source));
    if (ident == ALOOPER_POLL_ERROR)
    {
      break;
    }
    if (source != nullptr)
    {
      source->process(app, source);
    }
  }

  lwrcl_app.stop();
}
