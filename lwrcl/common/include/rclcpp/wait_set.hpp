#pragma once

#include "lwrcl.hpp"
#include "rclcpp/subscription.hpp"

#ifdef LWRCL_HAS_EXECUTOR_BASE
#include "core/wait_set.hpp"

namespace rclcpp
{
  template <bool ThreadSafe>
  using WaitSetTemplate = lwrcl::WaitSetTemplate<ThreadSafe>;
  using WaitSet = lwrcl::DynamicWaitSet;
  using ThreadSafeWaitSet = lwrcl::ThreadSafeWaitSet;
  template <size_t NumberOfSubscriptions, size_t NumberOfGuardCondtions, size_t NumberOfTimers,
            size_t NumberOfClients, size_t NumberOfServices, size_t NumberOfWaitables>
  using StaticWaitSet = lwrcl::StaticWaitSet<NumberOfSubscriptions, NumberOfGuardCondtions, NumberOfTimers,
                                             NumberOfClients, NumberOfServices, NumberOfWaitables>;
  template <class WaitSetT>
  using WaitResult = lwrcl::WaitResultTemplate<WaitSetT>;
  using GuardCondition = lwrcl::GuardCondition;
  using Waitable = lwrcl::Waitable;
  using SubscriptionWaitSetMask = lwrcl::SubscriptionWaitSetMask;
} // namespace rclcpp
#else
namespace rclcpp
{
  using WaitSet = lwrcl::WaitSet;
  using WaitResult = lwrcl::WaitResult;
} // namespace rclcpp
#endif

namespace rclcpp
{
  using WaitResultKind = lwrcl::WaitResultKind;
} // namespace rclcpp
