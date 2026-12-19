// rclcpp_lifecycle::State (ROS 2 Jazzy API). Header-only: a state is an id and a label.
#ifndef RCLCPP_LIFECYCLE__STATE_HPP_
#define RCLCPP_LIFECYCLE__STATE_HPP_

#include <cstdint>
#include <stdexcept>
#include <string>

#include "rclcpp_lifecycle/visibility_control.h"

namespace rclcpp_lifecycle
{
class State
{
public:
  // As rclcpp: a default-constructed state is "unknown" (id 0).
  State() : id_(0), label_("unknown") {}

  State(uint8_t id, const std::string &label) : id_(id), label_(label)
  {
    if (label_.empty()) throw std::runtime_error("Lifecycle State cannot have an empty label.");
  }

  State(const State &) = default;
  State &operator=(const State &) = default;
  virtual ~State() = default;

  uint8_t id() const { return id_; }
  std::string label() const { return label_; }

protected:
  void reset() noexcept
  {
    id_ = 0;
    label_ = "unknown";
  }

private:
  uint8_t id_;
  std::string label_;
};
} // namespace rclcpp_lifecycle

#endif // RCLCPP_LIFECYCLE__STATE_HPP_
