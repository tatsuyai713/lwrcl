// rclcpp::wait_for_message (rclcpp/wait_for_message.hpp of ROS 2 Jazzy).
// As rclcpp, the node is not spun: the next message is taken from the subscription, so the node's
// other callbacks do not run while waiting. Returns false on timeout or when rclcpp::ok() turns false.
// A negative time_to_wait waits without limit.
#ifndef LWRCL_RCLCPP_WAIT_FOR_MESSAGE_HPP_
#define LWRCL_RCLCPP_WAIT_FOR_MESSAGE_HPP_

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"

namespace rclcpp
{
namespace detail
{
  // rclcpp also has wait_for_message(out, subscription, context, time_to_wait); it is added with rclcpp::Context.
  template <class MsgT, class Rep, class Period>
  bool wait_for_message_on(MsgT &out, std::shared_ptr<rclcpp::Subscription<MsgT>> subscription,
                           std::chrono::duration<Rep, Period> time_to_wait)
  {
    if (!subscription) throw std::invalid_argument("wait_for_message: subscription is null");
    const bool forever = time_to_wait < std::chrono::duration<Rep, Period>::zero();
    const auto deadline = std::chrono::steady_clock::now() +
                          (forever ? std::chrono::steady_clock::duration::zero()
                                   : std::chrono::duration_cast<std::chrono::steady_clock::duration>(time_to_wait));
    // Polls at 1 ms: taking needs no executor, so the node's other callbacks never run here.
    while (rclcpp::ok())
    {
      rclcpp::MessageInfo info;
      if (subscription->take(out, info)) return true;
      if (!forever && std::chrono::steady_clock::now() >= deadline) return false;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
  }
} // namespace detail

  template <class MsgT, class Rep = int64_t, class Period = std::milli>
  bool wait_for_message(MsgT &out, rclcpp::Node::SharedPtr node, const std::string &topic,
                        std::chrono::duration<Rep, Period> time_to_wait = std::chrono::duration<Rep, Period>(-1),
                        const rclcpp::QoS &qos = rclcpp::SystemDefaultsQoS())
  {
    auto subscription = node->template create_subscription<MsgT>(topic, qos, [](std::shared_ptr<const MsgT>) {});
    return detail::wait_for_message_on<MsgT, Rep, Period>(out, subscription, time_to_wait);
  }
} // namespace rclcpp

#endif // LWRCL_RCLCPP_WAIT_FOR_MESSAGE_HPP_
