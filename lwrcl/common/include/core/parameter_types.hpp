#pragma once
#define LWRCL_CORE_PARAMETER_TYPES_HPP_ 1

// rcl_interfaces messages used by the parameter API (the generated classes of the data types
// package, as rclcpp uses them), and the callback handles of rclcpp::node_interfaces.

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

#include "parameter.hpp"
#include "rcl_interfaces/msg/list_parameters_result.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rcl_interfaces/msg/parameter_type.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"

namespace lwrcl
{
  using SetParametersResult = ::rcl_interfaces::msg::SetParametersResult;
} // namespace lwrcl

namespace lwrcl
{
  namespace detail
  {
    // Generated classes have public members (Cyclone DDS / Zenoh / Native) or accessors
    // (fastddsgen, rtiddsgen). These read and write either form.
#define LWRCL_PARAMETER_FIELD_ACCESS(field)                                                        \
  template <class M, class = void>                                                                 \
  struct has_##field##_member : std::false_type                                                    \
  {                                                                                                \
  };                                                                                               \
  template <class M>                                                                               \
  struct has_##field##_member<M, std::enable_if_t<std::is_member_object_pointer<decltype(&M::field)>::value>> \
      : std::true_type                                                                             \
  {                                                                                                \
  };                                                                                               \
  template <class M>                                                                               \
  auto get_##field(const M &m)                                                                     \
  {                                                                                                \
    if constexpr (has_##field##_member<M>::value) return m.field;                                  \
    else return m.field();                                                                         \
  }                                                                                                \
  template <class M, class V>                                                                      \
  void set_##field(M &m, V &&value)                                                                \
  {                                                                                                \
    if constexpr (has_##field##_member<M>::value) m.field = std::forward<V>(value);                \
    else m.field(std::forward<V>(value));                                                          \
  }
    LWRCL_PARAMETER_FIELD_ACCESS(successful)
    LWRCL_PARAMETER_FIELD_ACCESS(reason)
    LWRCL_PARAMETER_FIELD_ACCESS(read_only)
    LWRCL_PARAMETER_FIELD_ACCESS(dynamic_typing)
    LWRCL_PARAMETER_FIELD_ACCESS(floating_point_range)
    LWRCL_PARAMETER_FIELD_ACCESS(integer_range)
    LWRCL_PARAMETER_FIELD_ACCESS(from_value)
    LWRCL_PARAMETER_FIELD_ACCESS(to_value)
    LWRCL_PARAMETER_FIELD_ACCESS(step)
    LWRCL_PARAMETER_FIELD_ACCESS(description)
    LWRCL_PARAMETER_FIELD_ACCESS(additional_constraints)
#undef LWRCL_PARAMETER_FIELD_ACCESS

    inline ::lwrcl::SetParametersResult make_set_parameters_result(bool successful, const std::string &reason = "")
    {
      ::lwrcl::SetParametersResult result;
      set_successful(result, successful);
      set_reason(result, reason);
      return result;
    }

    // What LWRCL enforces from a ParameterDescriptor.
    struct ParameterConstraints
    {
      bool read_only = false;
      bool dynamic_typing = false;
      bool has_double_range = false;
      double double_from = 0.0;
      double double_to = 0.0;
      bool has_integer_range = false;
      int64_t integer_from = 0;
      int64_t integer_to = 0;
      // Kept for describe_parameters() and the range checks (as rclcpp).
      double double_step = 0.0;
      uint64_t integer_step = 0;
      std::string description;
      std::string additional_constraints;
      // The type of a parameter declared with declare_parameter(name, type) whose value is not set yet.
      ParameterType declared_type = PARAMETER_NOT_SET;
    };

    template <class Descriptor>
    ParameterConstraints constraints_from(const Descriptor &descriptor)
    {
      ParameterConstraints c;
      c.read_only = get_read_only(descriptor);
      c.dynamic_typing = get_dynamic_typing(descriptor);
      const auto doubles = get_floating_point_range(descriptor);
      if (!doubles.empty())
      {
        c.has_double_range = true;
        c.double_from = get_from_value(doubles.front());
        c.double_to = get_to_value(doubles.front());
        c.double_step = get_step(doubles.front());
      }
      const auto integers = get_integer_range(descriptor);
      if (!integers.empty())
      {
        c.has_integer_range = true;
        c.integer_from = get_from_value(integers.front());
        c.integer_to = get_to_value(integers.front());
        c.integer_step = get_step(integers.front());
      }
      c.description = get_description(descriptor);
      c.additional_constraints = get_additional_constraints(descriptor);
      return c;
    }
  } // namespace detail

  namespace node_interfaces
  {
    // rclcpp::node_interfaces::*SetParametersCallbackHandle. The node keeps only a weak reference:
    // as in rclcpp, the callback runs for as long as the returned handle is kept.
    struct PreSetParametersCallbackHandle
    {
      using SharedPtr = std::shared_ptr<PreSetParametersCallbackHandle>;
      using WeakPtr = std::weak_ptr<PreSetParametersCallbackHandle>;
      using PreSetParametersCallbackType = std::function<void(std::vector<Parameter> &)>;
      PreSetParametersCallbackType callback;
    };

    struct OnSetParametersCallbackHandle
    {
      using SharedPtr = std::shared_ptr<OnSetParametersCallbackHandle>;
      using WeakPtr = std::weak_ptr<OnSetParametersCallbackHandle>;
      using OnSetParametersCallbackType =
          std::function<::lwrcl::SetParametersResult(const std::vector<Parameter> &)>;
      using OnParametersSetCallbackType = OnSetParametersCallbackType;
      OnSetParametersCallbackType callback;
    };

    struct PostSetParametersCallbackHandle
    {
      using SharedPtr = std::shared_ptr<PostSetParametersCallbackHandle>;
      using WeakPtr = std::weak_ptr<PostSetParametersCallbackHandle>;
      using PostSetParametersCallbackType = std::function<void(const std::vector<Parameter> &)>;
      PostSetParametersCallbackType callback;
    };
  } // namespace node_interfaces
} // namespace lwrcl
