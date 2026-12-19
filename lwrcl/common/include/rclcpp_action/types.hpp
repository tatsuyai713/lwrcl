// rclcpp_action/types.hpp for LWRCL: the types of rclcpp_action (ROS 2 Jazzy).
#ifndef RCLCPP_ACTION__TYPES_HPP_
#define RCLCPP_ACTION__TYPES_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>

#include "rclcpp/rclcpp.hpp"
#include "action_msgs/msg/goal_info.hpp"
#include "action_msgs/msg/goal_status.hpp"
#include "action_msgs/msg/goal_status_array.hpp"
#include "unique_identifier_msgs/msg/uuid.hpp"

// rcl_action's options as plain structs (only the members LWRCL uses: the QoS of the action's
// services and topics are rcl_action's defaults and cannot be changed).
#ifndef LWRCL_RCL_ACTION_OPTIONS_DEFINED
#define LWRCL_RCL_ACTION_OPTIONS_DEFINED
#ifndef RCL_S_TO_NS
#define RCL_S_TO_NS(seconds) ((seconds) * (1000LL * 1000LL * 1000LL))
#endif
#ifndef RCL_MS_TO_NS
#define RCL_MS_TO_NS(milliseconds) ((milliseconds) * (1000LL * 1000LL))
#endif
struct rcl_action_duration_t
{
  int64_t nanoseconds;
};
struct rcl_action_server_options_t
{
  // How long a goal's result stays available after the goal reached a terminal state (rcl_action
  // default: 15 minutes). Expired goals leave the status topic and get_result answers STATUS_UNKNOWN.
  rcl_action_duration_t result_timeout;
};
struct rcl_action_client_options_t
{
  int reserved;
};
inline rcl_action_server_options_t rcl_action_server_get_default_options()
{
  return rcl_action_server_options_t{{RCL_S_TO_NS(15 * 60)}};
}
inline rcl_action_client_options_t rcl_action_client_get_default_options()
{
  return rcl_action_client_options_t{0};
}
#endif

namespace rclcpp_action
{
using GoalUUID = std::array<uint8_t, 16>;
using GoalStatus = action_msgs::msg::GoalStatus;
using GoalInfo = action_msgs::msg::GoalInfo;

// As rclcpp_action: the bytes in hex, without padding.
inline std::string to_string(const GoalUUID &goal_id)
{
  std::stringstream stream;
  stream << std::hex;
  for (const auto &element : goal_id) stream << static_cast<int>(element);
  return stream.str();
}

namespace detail
{
// action_msgs/msg/GoalStatus constants and action_msgs/srv/CancelGoal return codes.
constexpr int8_t STATUS_UNKNOWN = 0;
constexpr int8_t STATUS_ACCEPTED = 1;
constexpr int8_t STATUS_EXECUTING = 2;
constexpr int8_t STATUS_CANCELING = 3;
constexpr int8_t STATUS_SUCCEEDED = 4;
constexpr int8_t STATUS_CANCELED = 5;
constexpr int8_t STATUS_ABORTED = 6;
constexpr int8_t CANCEL_ERROR_NONE = 0;
constexpr int8_t CANCEL_ERROR_REJECTED = 1;
constexpr int8_t CANCEL_ERROR_UNKNOWN_GOAL_ID = 2;
constexpr int8_t CANCEL_ERROR_GOAL_TERMINATED = 3;

inline bool is_active(int8_t status)
{
  return status == STATUS_ACCEPTED || status == STATUS_EXECUTING || status == STATUS_CANCELING;
}

inline bool is_zero(const GoalUUID &id)
{
  for (auto b : id)
    if (b) return false;
  return true;
}

template <class TimeMsg>
inline int64_t stamp_ns(const TimeMsg &t)
{
  return static_cast<int64_t>(t.sec) * 1000000000LL + static_cast<int64_t>(t.nanosec);
}

template <class TimeMsg>
inline void set_stamp(TimeMsg &t, int64_t ns)
{
  int64_t sec = ns / 1000000000LL;
  int64_t rem = ns % 1000000000LL;
  if (rem < 0)
  {
    rem += 1000000000LL;
    --sec;
  }
  t.sec = static_cast<decltype(t.sec)>(sec);
  t.nanosec = static_cast<decltype(t.nanosec)>(rem);
}

template <class...>
constexpr bool always_false = false;

template <class T, class = void>
struct has_node_base_interface : std::false_type
{
};
template <class T>
struct has_node_base_interface<T, std::void_t<decltype(std::declval<T &>().get_node_base_interface())>>
    : std::true_type
{
};

template <class P>
rclcpp::Node *resolve_node(const P &node);

// The rclcpp::Node behind what create_server()/create_client() were given: an rclcpp::Node (or a
// class derived from it) by raw or smart pointer, anything with get_node_base_interface() (e.g. an
// rclcpp_lifecycle::LifecycleNode) or a node interface implemented by an rclcpp::Node.
template <class E>
rclcpp::Node *resolve_node_ref(E &e)
{
  using Plain = std::remove_cv_t<E>;
  if constexpr (std::is_base_of_v<rclcpp::Node, Plain>)
  {
    return const_cast<rclcpp::Node *>(static_cast<const rclcpp::Node *>(&e));
  }
  else if constexpr (has_node_base_interface<E>::value)
  {
    return resolve_node(e.get_node_base_interface());
  }
  else if constexpr (std::is_polymorphic_v<Plain>)
  {
    auto *node = dynamic_cast<rclcpp::Node *>(const_cast<Plain *>(&e));
    if (!node) throw std::invalid_argument("rclcpp_action: the node interface does not belong to an rclcpp::Node");
    return node;
  }
  else
  {
    static_assert(always_false<E>, "rclcpp_action: pass an rclcpp::Node (pointer) or a node interface");
    return nullptr;
  }
}

template <class P>
rclcpp::Node *resolve_node(const P &node)
{
  if (!node) throw std::invalid_argument("rclcpp_action: node is null");
  return resolve_node_ref(*node);
}

// Stops a service where the backend can (Zenoh: undeclares it), so a destroyed action server is
// no longer advertised.
template <class T, class = void>
struct has_stop : std::false_type
{
};
template <class T>
struct has_stop<T, std::void_t<decltype(std::declval<T &>().stop())>> : std::true_type
{
};
template <class Ptr>
void stop_entity(const Ptr &p)
{
  if constexpr (has_stop<typename Ptr::element_type>::value)
  {
    if (p) p->stop();
  }
}
} // namespace detail
} // namespace rclcpp_action

namespace std
{
template <>
struct less<rclcpp_action::GoalUUID>
{
  bool operator()(const rclcpp_action::GoalUUID &lhs, const rclcpp_action::GoalUUID &rhs) const
  {
    return lhs < rhs;
  }
};

template <>
struct hash<rclcpp_action::GoalUUID>
{
  size_t operator()(const rclcpp_action::GoalUUID &uuid) const noexcept
  {
    constexpr size_t FNV_prime = static_cast<size_t>(1099511628211ull);
    size_t result = static_cast<size_t>(14695981039346656037ull);
    for (const auto &byte : uuid)
    {
      result ^= byte;
      result *= FNV_prime;
    }
    return result;
  }
};
} // namespace std

#endif // RCLCPP_ACTION__TYPES_HPP_
