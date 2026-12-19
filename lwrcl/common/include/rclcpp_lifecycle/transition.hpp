// rclcpp_lifecycle::Transition (ROS 2 Jazzy API). Header-only.
#ifndef RCLCPP_LIFECYCLE__TRANSITION_HPP_
#define RCLCPP_LIFECYCLE__TRANSITION_HPP_

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "rclcpp_lifecycle/state.hpp"
#include "rclcpp_lifecycle/visibility_control.h"

namespace rclcpp_lifecycle
{
class Transition
{
public:
  Transition() = delete;

  // A transition named only by id (and label), e.g. for trigger_transition(). As rclcpp, it has no
  // start and goal state: start_state()/goal_state() throw.
  explicit Transition(uint8_t id, const std::string &label = "") : id_(id), label_(label) {}

  Transition(uint8_t id, const std::string &label, State &&start, State &&goal)
      : id_(id), label_(label), start_(std::make_shared<State>(std::move(start))),
        goal_(std::make_shared<State>(std::move(goal)))
  {
  }

  Transition(const Transition &) = default;
  Transition &operator=(const Transition &) = default;
  virtual ~Transition() = default;

  uint8_t id() const { return id_; }
  std::string label() const { return label_; }

  State start_state() const
  {
    if (!start_) throw std::runtime_error("rcl_lifecycle_state_handle is null");
    return *start_;
  }

  State goal_state() const
  {
    if (!goal_) throw std::runtime_error("rcl_lifecycle_state_handle is null");
    return *goal_;
  }

protected:
  void reset() noexcept
  {
    start_.reset();
    goal_.reset();
  }

private:
  uint8_t id_;
  std::string label_;
  std::shared_ptr<const State> start_;
  std::shared_ptr<const State> goal_;
};
} // namespace rclcpp_lifecycle

#endif // RCLCPP_LIFECYCLE__TRANSITION_HPP_
