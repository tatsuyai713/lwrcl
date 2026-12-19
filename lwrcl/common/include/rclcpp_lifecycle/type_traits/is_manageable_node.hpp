// rclcpp_lifecycle/type_traits/is_manageable_node.hpp (ROS 2 Jazzy API, global namespace as there).
#ifndef RCLCPP_LIFECYCLE__TYPE_TRAITS__IS_MANAGEABLE_NODE_HPP_
#define RCLCPP_LIFECYCLE__TYPE_TRAITS__IS_MANAGEABLE_NODE_HPP_

#include <type_traits>
#include <utility>

template <class T, typename = void>
struct has_on_activate
{
  static constexpr bool value = false;
};

template <class T>
struct has_on_activate<
    T, typename std::enable_if<std::is_same<void, decltype(std::declval<T>().on_activate())>::value>::type>
{
  static constexpr bool value = true;
};

template <class T, typename = void>
struct has_on_deactivate
{
  static constexpr bool value = false;
};

template <class T>
struct has_on_deactivate<
    T, typename std::enable_if<std::is_same<void, decltype(std::declval<T>().on_deactivate())>::value>::type>
{
  static constexpr bool value = true;
};

template <class T, typename = void>
struct is_manageable_node : std::false_type
{
};

template <class T>
struct is_manageable_node<
    T, typename std::enable_if<has_on_activate<T>::value && has_on_deactivate<T>::value>::type> : std::true_type
{
};

#endif // RCLCPP_LIFECYCLE__TYPE_TRAITS__IS_MANAGEABLE_NODE_HPP_
