#ifndef LWRCL_SIM_TIME_SUPPORT_HPP_
#define LWRCL_SIM_TIME_SUPPORT_HPP_

// Internal helper shared by every backend's lwrcl.cpp (include it after the
// backend's lwrcl.hpp). It implements ROS 2 simulation time: with the
// use_sim_time parameter set, the node's ROS_TIME clock follows the
// rosgraph_msgs/msg/Clock messages published on /clock (by Gazebo,
// `ros2 bag play --clock`, ...).
//
// Like rclcpp's clock thread, /clock is received by a hidden node on a
// dedicated thread, so the clock keeps advancing even while the owning node is
// blocked in Rate::sleep() or is not being spun at all.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <thread>

#include <rosgraph_msgs/msg/clock.hpp>

#include "clock_time_duration.hpp"
#include "logger.hpp"
#include "parameter.hpp"
#include "qos.hpp"

namespace lwrcl
{
  namespace detail
  {
    inline const char *sim_clock_node_prefix() { return "_lwrcl_clock_"; }

    // The hidden /clock node must never start a time source of its own (it
    // inherits "-p use_sim_time:=true" like every other node).
    inline bool is_sim_clock_node_name(const std::string &name)
    {
      return name.rfind(sim_clock_node_prefix(), 0) == 0;
    }

    inline int64_t clock_message_to_nanoseconds(const rosgraph_msgs::msg::Clock &msg)
    {
      return static_cast<int64_t>(msg.clock.sec) * 1000000000LL + static_cast<int64_t>(msg.clock.nanosec);
    }

    template <typename NodeT>
    class SimTimeSource
    {
    public:
      template <typename ParticipantT>
      SimTimeSource(
          const ParticipantT &participant, const std::string &owner_name,
          const std::string &owner_namespace, const Clock::SharedPtr &clock)
          : clock_(clock)
      {
        clock_->enable_ros_time_override();
        try
        {
          start(participant, owner_name, owner_namespace);
        }
        catch (...)
        {
          if (node_)
          {
            node_->shutdown();
          }
          clock_->disable_ros_time_override();
          throw;
        }
      }

    private:
      template <typename ParticipantT>
      void start(const ParticipantT &participant, const std::string &owner_name, const std::string &owner_namespace)
      {
        using ClockMsg = rosgraph_msgs::msg::Clock;
        node_ = std::make_shared<NodeT>(participant, sim_clock_node_prefix() + owner_name, owner_namespace);

        Clock target = *clock_; // shares the override state with the owner's clock
        std::function<void(std::shared_ptr<ClockMsg>)> callback =
            [target](std::shared_ptr<ClockMsg> msg) mutable {
              if (msg)
              {
                target.set_ros_time_override(Time(clock_message_to_nanoseconds(*msg)));
              }
            };
        subscription_ = node_->template create_subscription<ClockMsg>("/clock", ClockQoS(), std::move(callback));

        thread_ = std::thread([this]() {
          try
          {
            lwrcl::spin(node_);
          }
          catch (...)
          {
          }
          finished_.store(true, std::memory_order_release);
        });
      }

    public:
      ~SimTimeSource()
      {
        // spin() clears the node's stop flag when it starts, so keep asking
        // until the thread has actually left it.
        while (!finished_.load(std::memory_order_acquire))
        {
          node_->stop_spin();
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        if (thread_.joinable())
        {
          thread_.join();
        }
        subscription_.reset();
        node_->shutdown();
        node_.reset();
        clock_->disable_ros_time_override();
      }

      SimTimeSource(const SimTimeSource &) = delete;
      SimTimeSource &operator=(const SimTimeSource &) = delete;

    private:
      Clock::SharedPtr clock_;
      std::shared_ptr<NodeT> node_;
      std::shared_ptr<void> subscription_;
      std::thread thread_;
      std::atomic<bool> finished_{false};
    };

    // Reads a use_sim_time value; rejects non-bool values like rclcpp does.
    inline bool use_sim_time_from_parameter(const Parameter &param, bool &value)
    {
      if (param.get_type() != Parameter::Type::BOOL)
      {
        lwrcl::log(WARN, "use_sim_time must be a bool; ignoring the given value.");
        return false;
      }
      value = param.as_bool();
      return true;
    }
  } // namespace detail
} // namespace lwrcl

#endif // LWRCL_SIM_TIME_SUPPORT_HPP_
