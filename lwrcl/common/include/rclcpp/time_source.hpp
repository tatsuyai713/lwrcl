#pragma once

#include "rclcpp/node.hpp"

namespace rclcpp
{
  // rclcpp::TimeSource. LWRCL nodes run their own time source (use_sim_time drives the node clock
  // from /clock on a thread of its own), so a TimeSource connects clocks to that of the attached
  // node: an attached clock shares the node clock's ROS time. Attach and detach clocks while no
  // other thread uses them (attaching replaces the clock's state).
  class TimeSource
  {
  public:
    using SharedPtr = std::shared_ptr<TimeSource>;

    explicit TimeSource(std::shared_ptr<rclcpp::Node> node, const rclcpp::QoS &qos = rclcpp::ClockQoS(),
                        bool use_clock_thread = true)
        : qos_(qos), use_clock_thread_(use_clock_thread)
    {
      attachNode(std::move(node));
    }
    explicit TimeSource(const rclcpp::QoS &qos = rclcpp::ClockQoS(), bool use_clock_thread = true)
        : qos_(qos), use_clock_thread_(use_clock_thread)
    {
    }
    TimeSource(const TimeSource &) = delete;
    TimeSource &operator=(const TimeSource &) = delete;
    ~TimeSource() { detachNode(); }

    void attachNode(rclcpp::Node::SharedPtr node)
    {
      if (!node) throw std::invalid_argument("node is null");
      node_clock_ = node->get_clock();
      for (auto &c : clocks_) *c = *node_clock_;
    }
    template <class Base, class... Rest>
    void attachNode(std::shared_ptr<Base> node_base, Rest &&...)
    {
      attachNode(node_base->lwrcl_shared_node());
    }
    void detachNode()
    {
      for (auto &c : clocks_) *c = rclcpp::Clock(RCL_ROS_TIME);
      node_clock_.reset();
    }
    void attachClock(rclcpp::Clock::SharedPtr clock)
    {
      if (!clock) throw std::invalid_argument("clock is null");
      if (clock->get_clock_type() != RCL_ROS_TIME)
        throw std::invalid_argument("Cannot attach clock to a time source that's not a ROS clock");
      if (node_clock_ && clock != node_clock_) *clock = *node_clock_;
      clocks_.push_back(std::move(clock));
    }
    void detachClock(rclcpp::Clock::SharedPtr clock)
    {
      for (auto it = clocks_.begin(); it != clocks_.end(); ++it)
      {
        if (*it != clock) continue;
        if (clock != node_clock_) *clock = rclcpp::Clock(RCL_ROS_TIME);
        clocks_.erase(it);
        return;
      }
    }
    bool get_use_clock_thread() { return use_clock_thread_; }
    void set_use_clock_thread(bool use_clock_thread) { use_clock_thread_ = use_clock_thread; }
    bool clock_thread_is_joinable() { return false; }

  private:
    rclcpp::QoS qos_;
    bool use_clock_thread_;
    rclcpp::Clock::SharedPtr node_clock_;
    std::vector<rclcpp::Clock::SharedPtr> clocks_;
  };
} // namespace rclcpp
