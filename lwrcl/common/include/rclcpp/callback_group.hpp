#pragma once

#include "core/callback_group.hpp"
#include "rclcpp/qos.hpp"

namespace rclcpp
{
  using CallbackGroup = lwrcl::CallbackGroup;
  using CallbackGroupType = lwrcl::CallbackGroupType;
  using IntraProcessSetting = lwrcl::IntraProcessSetting;
  using PublisherOptions = lwrcl::PublisherOptions;
  using SubscriptionOptions = lwrcl::SubscriptionOptions;
  using PublisherOptionsBase = lwrcl::PublisherOptionsBase;
  using SubscriptionOptionsBase = lwrcl::SubscriptionOptionsBase;
  using PublisherEventCallbacks = lwrcl::PublisherEventCallbacks;
  using SubscriptionEventCallbacks = lwrcl::SubscriptionEventCallbacks;
  using QOSDeadlineRequestedInfo = lwrcl::QOSDeadlineRequestedInfo;
  using QOSDeadlineOfferedInfo = lwrcl::QOSDeadlineOfferedInfo;
  using QOSLivelinessChangedInfo = lwrcl::QOSLivelinessChangedInfo;
  using QOSLivelinessLostInfo = lwrcl::QOSLivelinessLostInfo;
  using QOSMessageLostInfo = lwrcl::QOSMessageLostInfo;
  using QOSOfferedIncompatibleQoSInfo = lwrcl::QOSOfferedIncompatibleQoSInfo;
  using QOSRequestedIncompatibleQoSInfo = lwrcl::QOSRequestedIncompatibleQoSInfo;
  using IncompatibleTypeInfo = lwrcl::IncompatibleTypeInfo;
  using MatchedInfo = lwrcl::MatchedInfo;
  using QOSDeadlineRequestedCallbackType = lwrcl::QOSDeadlineRequestedCallbackType;
  using QOSDeadlineOfferedCallbackType = lwrcl::QOSDeadlineOfferedCallbackType;
  using QOSLivelinessChangedCallbackType = lwrcl::QOSLivelinessChangedCallbackType;
  using QOSLivelinessLostCallbackType = lwrcl::QOSLivelinessLostCallbackType;
  using QOSMessageLostCallbackType = lwrcl::QOSMessageLostCallbackType;
  using QOSOfferedIncompatibleQoSCallbackType = lwrcl::QOSOfferedIncompatibleQoSCallbackType;
  using QOSRequestedIncompatibleQoSCallbackType = lwrcl::QOSRequestedIncompatibleQoSCallbackType;
  using IncompatibleTypeCallbackType = lwrcl::IncompatibleTypeCallbackType;
  using PublisherMatchedCallbackType = lwrcl::PublisherMatchedCallbackType;
  using SubscriptionMatchedCallbackType = lwrcl::SubscriptionMatchedCallbackType;
  using QosPolicyKind = lwrcl::QosPolicyKind;
  using QosOverridingOptions = lwrcl::QosOverridingOptions;
  using TopicStatisticsState = lwrcl::TopicStatisticsState;
  using IntraProcessBufferType = lwrcl::IntraProcessBufferType;
  template <typename Allocator = std::allocator<void>>
  using PublisherOptionsWithAllocator = lwrcl::PublisherOptionsWithAllocator<Allocator>;
  template <typename Allocator = std::allocator<void>>
  using SubscriptionOptionsWithAllocator = lwrcl::SubscriptionOptionsWithAllocator<Allocator>;
} // namespace rclcpp
