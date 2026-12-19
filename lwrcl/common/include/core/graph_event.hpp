#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include "qos.hpp"

namespace lwrcl
{
  // rosidl_type_hash_t (rosidl_runtime_c/type_hash.h).
  struct lwrcl_rosidl_type_hash_t
  {
    uint8_t version = 0;
    uint8_t value[32] = {};
  };

  // rclcpp::EndpointType / rclcpp::TopicEndpointInfo.
  enum class EndpointType
  {
    Invalid = 0,
    Publisher,
    Subscription
  };

  class TopicEndpointInfo
  {
  public:
    TopicEndpointInfo() : qos_profile_(10) {}
    std::string &node_name() { return node_name_; }
    const std::string &node_name() const { return node_name_; }
    std::string &node_namespace() { return node_namespace_; }
    const std::string &node_namespace() const { return node_namespace_; }
    std::string &topic_type() { return topic_type_; }
    const std::string &topic_type() const { return topic_type_; }
    EndpointType &endpoint_type() { return endpoint_type_; }
    const EndpointType &endpoint_type() const { return endpoint_type_; }
    std::array<uint8_t, 16> &endpoint_gid() { return endpoint_gid_; }
    const std::array<uint8_t, 16> &endpoint_gid() const { return endpoint_gid_; }
    QoS &qos_profile() { return qos_profile_; }
    const QoS &qos_profile() const { return qos_profile_; }
    lwrcl_rosidl_type_hash_t &topic_type_hash() { return topic_type_hash_; }
    const lwrcl_rosidl_type_hash_t &topic_type_hash() const { return topic_type_hash_; }

  private:
    std::string node_name_;
    std::string node_namespace_;
    std::string topic_type_;
    EndpointType endpoint_type_ = EndpointType::Invalid;
    std::array<uint8_t, 16> endpoint_gid_{};
    QoS qos_profile_;
    lwrcl_rosidl_type_hash_t topic_type_hash_;
  };

  // rclcpp::Event (graph events).
  class Event
  {
  public:
    using SharedPtr = std::shared_ptr<Event>;
    using WeakPtr = std::weak_ptr<Event>;
    Event() = default;
    Event(const Event &) = delete;
    Event &operator=(const Event &) = delete;
    bool set() { return state_.exchange(true); }
    bool check() { return state_.load(); }
    bool check_and_clear() { return state_.exchange(false); }

  private:
    std::atomic_bool state_{false};
  };
} // namespace lwrcl
