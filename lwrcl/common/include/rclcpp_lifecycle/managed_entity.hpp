// rclcpp_lifecycle::ManagedEntityInterface / SimpleManagedEntity (ROS 2 Jazzy API). Header-only.
#ifndef RCLCPP_LIFECYCLE__MANAGED_ENTITY_HPP_
#define RCLCPP_LIFECYCLE__MANAGED_ENTITY_HPP_

#include <atomic>

#include "rclcpp_lifecycle/visibility_control.h"

namespace rclcpp_lifecycle
{
// Base class for lifecycle entities, like LifecyclePublisher.
class ManagedEntityInterface
{
public:
  virtual ~ManagedEntityInterface() {}
  virtual void on_activate() = 0;
  virtual void on_deactivate() = 0;
};

// A simple implementation of ManagedEntityInterface which toggles a flag.
class SimpleManagedEntity : public ManagedEntityInterface
{
public:
  ~SimpleManagedEntity() override = default;
  void on_activate() override { activated_.store(true); }
  void on_deactivate() override { activated_.store(false); }
  bool is_activated() const { return activated_.load(); }

private:
  std::atomic<bool> activated_{false};
};
} // namespace rclcpp_lifecycle

#endif // RCLCPP_LIFECYCLE__MANAGED_ENTITY_HPP_
