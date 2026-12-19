#pragma once

#include "lwrcl.hpp"

namespace rclcpp
{
  // Common bases of the entity classes, e.g. to keep different subscriptions in one container.
#ifdef LWRCL_NATIVE_IPC
  using SubscriptionBase = lwrcl::inprocess::Pending;
  using ServiceBase = lwrcl::native::ServiceBase;
  using ClientBase = lwrcl::native::ClientBase;
#else
  using SubscriptionBase = lwrcl::ISubscription;
  using ServiceBase = lwrcl::IService;
  using ClientBase = lwrcl::IClient;
#endif
  using PublisherBase = lwrcl::IPublisher;
} // namespace rclcpp
