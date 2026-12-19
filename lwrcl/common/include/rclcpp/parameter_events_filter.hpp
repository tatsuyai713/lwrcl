#ifndef RCLCPP__PARAMETER_EVENTS_FILTER_HPP_
#define RCLCPP__PARAMETER_EVENTS_FILTER_HPP_

// rclcpp::ParameterEventsFilter (Jazzy API). Uses the generated rcl_interfaces::msg::ParameterEvent
// (link the rcl_interfaces message library, as with rclcpp).

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/parameter.hpp"
#include "rcl_interfaces/msg/parameter_event.hpp"

namespace lwrcl
{
  class ParameterEventsFilter
  {
  public:
    using SharedPtr = std::shared_ptr<ParameterEventsFilter>;
    enum class EventType
    {
      NEW,
      DELETED,
      CHANGED
    };
    using EventPair = std::pair<EventType, rcl_interfaces::msg::Parameter *>;

    // The parameters of the event whose name is in names and whose kind is in types.
    ParameterEventsFilter(std::shared_ptr<const rcl_interfaces::msg::ParameterEvent> event,
                          const std::vector<std::string> &names, const std::vector<EventType> &types)
        : event_(std::move(event))
    {
      auto has = [](const auto &list, const auto &value) {
        for (const auto &v : list)
          if (v == value) return true;
        return false;
      };
      auto add = [&](EventType type, const std::vector<rcl_interfaces::msg::Parameter> &params) {
        if (!has(types, type)) return;
        for (const auto &p : params)
          if (has(names, p.name)) result_.emplace_back(type, const_cast<rcl_interfaces::msg::Parameter *>(&p));
      };
      add(EventType::NEW, event_->new_parameters);
      add(EventType::CHANGED, event_->changed_parameters);
      add(EventType::DELETED, event_->deleted_parameters);
    }

    const std::vector<EventPair> &get_events() const { return result_; }

  private:
    std::vector<EventPair> result_;
    std::shared_ptr<const rcl_interfaces::msg::ParameterEvent> event_;
  };
} // namespace lwrcl

namespace rclcpp
{
  using ParameterEventsFilter = ::lwrcl::ParameterEventsFilter;
} // namespace rclcpp

#endif // RCLCPP__PARAMETER_EVENTS_FILTER_HPP_
