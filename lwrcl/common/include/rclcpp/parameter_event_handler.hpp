#ifndef RCLCPP__PARAMETER_EVENT_HANDLER_HPP_
#define RCLCPP__PARAMETER_EVENT_HANDLER_HPP_

// rclcpp::ParameterEventHandler (Jazzy API) for the Zenoh and Native backends. Header-only.
// Callbacks run in the executor of the handler's node, as rclcpp. The rcl_interfaces message
// library is needed only by programs that use rcl_interfaces::msg::ParameterEvent themselves
// (event callbacks, get_parameter(s)_from_event()): those functions are templates on the event type.

#include <algorithm>
#include <functional>
#include <list>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/parameter_client.hpp"

#if defined(LWRCL_CORE_PARAMETER_TYPES_HPP_) && (defined(LWRCL_NATIVE_IPC) || defined(LWRCL_ZENOH_TYPE_HASH_HPP_))
namespace lwrcl
{
  struct ParameterCallbackHandle
  {
    using SharedPtr = std::shared_ptr<ParameterCallbackHandle>;
    using WeakPtr = std::weak_ptr<ParameterCallbackHandle>;
    using UniquePtr = std::unique_ptr<ParameterCallbackHandle>;
    using ParameterCallbackType = std::function<void(const Parameter &)>;
    std::string parameter_name;
    std::string node_name;
    ParameterCallbackType callback;
  };

  struct ParameterEventCallbackHandle
  {
    using SharedPtr = std::shared_ptr<ParameterEventCallbackHandle>;
    using WeakPtr = std::weak_ptr<ParameterEventCallbackHandle>;
    using UniquePtr = std::unique_ptr<ParameterEventCallbackHandle>;
    using ParameterEventCallbackType = std::function<void(const rcl_interfaces::msg::ParameterEvent &)>;
    ParameterEventCallbackType callback;
    // LWRCL: the callback above, fed from the wire type.
    std::function<void(const parameter_wire::ParameterEvent &)> lwrcl_dispatch;
  };

  class ParameterEventHandler
  {
  public:
    using SharedPtr = std::shared_ptr<ParameterEventHandler>;
    using ParameterEventCallbackType = ParameterEventCallbackHandle::ParameterEventCallbackType;
    using ParameterCallbackType = ParameterCallbackHandle::ParameterCallbackType;

    template <class NodeT>
    explicit ParameterEventHandler(NodeT &&node, const QoS &qos = ParameterEventsQoS())
        : callbacks_(std::make_shared<Callbacks>())
    {
      Node *n = parameter_client_detail::node_pointer(std::forward<NodeT>(node));
      if (!n) throw std::invalid_argument("ParameterEventHandler needs a node");
      node_name_ = n->get_fully_qualified_name();
      node_namespace_ = n->get_namespace();
      parameter_wire::register_type_hashes();
      event_subscription_ = n->template create_subscription<parameter_wire::ParameterEvent>(
          "/parameter_events", qos, [callbacks = callbacks_](std::shared_ptr<const parameter_wire::ParameterEvent> event) {
            callbacks->dispatch(*event);
          });
    }

    // The callback takes const rcl_interfaces::msg::ParameterEvent & (as rclcpp).
    template <class CallbackT, class EventT = parameter_client_detail::event_type_of<CallbackT>>
    ParameterEventCallbackHandle::SharedPtr add_parameter_event_callback(CallbackT &&callback)
    {
      auto handle = std::make_shared<ParameterEventCallbackHandle>();
      handle->callback = std::forward<CallbackT>(callback);
      std::weak_ptr<ParameterEventCallbackHandle> weak = handle;
      handle->lwrcl_dispatch = [weak](const parameter_wire::ParameterEvent &wire) {
        if (auto h = weak.lock())
          if (h->callback) h->callback(parameter_msg::convert_event<EventT>(wire));
      };
      std::lock_guard<std::recursive_mutex> lock(callbacks_->mutex);
      callbacks_->event_callbacks.push_front(handle);
      return handle;
    }

    void remove_parameter_event_callback(ParameterEventCallbackHandle::SharedPtr callback_handle)
    {
      std::lock_guard<std::recursive_mutex> lock(callbacks_->mutex);
      auto &list = callbacks_->event_callbacks;
      auto it = std::find_if(list.begin(), list.end(), [&](const auto &w) { return w.lock() == callback_handle; });
      if (it == list.end()) throw std::runtime_error("Callback doesn't exist");
      list.erase(it);
    }

    ParameterCallbackHandle::SharedPtr add_parameter_callback(const std::string &parameter_name,
                                                              ParameterCallbackType callback,
                                                              const std::string &node_name = "")
    {
      auto handle = std::make_shared<ParameterCallbackHandle>();
      handle->callback = std::move(callback);
      handle->parameter_name = parameter_name;
      handle->node_name = resolve_path(node_name);
      std::lock_guard<std::recursive_mutex> lock(callbacks_->mutex);
      callbacks_->parameter_callbacks[{handle->parameter_name, handle->node_name}].push_front(handle);
      return handle;
    }

    void remove_parameter_callback(ParameterCallbackHandle::SharedPtr callback_handle)
    {
      if (!callback_handle) throw std::runtime_error("Callback doesn't exist");
      std::lock_guard<std::recursive_mutex> lock(callbacks_->mutex);
      auto key = std::make_pair(callback_handle->parameter_name, callback_handle->node_name);
      auto entry = callbacks_->parameter_callbacks.find(key);
      if (entry == callbacks_->parameter_callbacks.end()) throw std::runtime_error("Callback doesn't exist");
      auto &list = entry->second;
      auto it = std::find_if(list.begin(), list.end(), [&](const auto &w) { return w.lock() == callback_handle; });
      if (it == list.end()) throw std::runtime_error("Callback doesn't exist");
      list.erase(it);
      if (list.empty()) callbacks_->parameter_callbacks.erase(entry);
    }

    // As rclcpp: only events of these nodes reach the callbacks (empty: all nodes).
    bool configure_nodes_filter(const std::vector<std::string> &node_names)
    {
      std::lock_guard<std::recursive_mutex> lock(callbacks_->mutex);
      callbacks_->nodes_filter.clear();
      for (const auto &name : node_names) callbacks_->nodes_filter.push_back(resolve_path(name));
      return true;
    }

    // A new or changed parameter of the event (of node_name, when given).
    template <class EventT>
    static bool get_parameter_from_event(const EventT &event, Parameter &parameter,
                                         const std::string &parameter_name, const std::string &node_name = "")
    {
      if (!node_name.empty() && event.node != node_name) return false;
      for (const auto *list : {&event.new_parameters, &event.changed_parameters})
      {
        for (const auto &p : *list)
        {
          if (p.name == parameter_name)
          {
            parameter = parameter_msg::parameter_from_msg(p);
            return true;
          }
        }
      }
      return false;
    }

    template <class EventT>
    static Parameter get_parameter_from_event(const EventT &event, const std::string &parameter_name,
                                              const std::string &node_name = "")
    {
      Parameter p;
      if (!get_parameter_from_event(event, p, parameter_name, node_name))
      {
        if (event.node == node_name)
          return Parameter(parameter_name);
        throw std::runtime_error("The node name '" + node_name + "' of parameter '" + parameter_name +
                                 "' doesn't match the node name '" + std::string(event.node) + "' in parameter event");
      }
      return p;
    }

    template <class EventT>
    static std::vector<Parameter> get_parameters_from_event(const EventT &event)
    {
      std::vector<Parameter> params;
      for (const auto &p : event.new_parameters) params.push_back(parameter_msg::parameter_from_msg(p));
      for (const auto &p : event.changed_parameters) params.push_back(parameter_msg::parameter_from_msg(p));
      return params;
    }

  private:
    struct PairHash
    {
      size_t operator()(const std::pair<std::string, std::string> &p) const
      {
        return std::hash<std::string>()(p.first) ^ (std::hash<std::string>()(p.second) << 1);
      }
    };

    struct Callbacks
    {
      std::recursive_mutex mutex;
      std::unordered_map<std::pair<std::string, std::string>, std::list<ParameterCallbackHandle::WeakPtr>, PairHash>
          parameter_callbacks;
      std::list<ParameterEventCallbackHandle::WeakPtr> event_callbacks;
      std::vector<std::string> nodes_filter;

      void dispatch(const parameter_wire::ParameterEvent &event)
      {
        std::lock_guard<std::recursive_mutex> lock(mutex);
        if (!nodes_filter.empty() &&
            std::find(nodes_filter.begin(), nodes_filter.end(), event.node) == nodes_filter.end())
          return;
        for (auto &entry : parameter_callbacks)
        {
          Parameter p;
          if (!get_parameter_from_event(event, p, entry.first.first, entry.first.second)) continue;
          for (auto it = entry.second.begin(); it != entry.second.end();)
          {
            if (auto h = it->lock())
            {
              if (h->callback) h->callback(p);
              ++it;
            }
            else
            {
              it = entry.second.erase(it);
            }
          }
        }
        for (auto it = event_callbacks.begin(); it != event_callbacks.end();)
        {
          if (auto h = it->lock())
          {
            if (h->lwrcl_dispatch) h->lwrcl_dispatch(event);
            ++it;
          }
          else
          {
            it = event_callbacks.erase(it);
          }
        }
      }
    };

    std::string resolve_path(const std::string &path) const
    {
      if (path.empty()) return node_name_;
      if (path.front() == '/') return path;
      if (node_namespace_ == "/" || node_namespace_.empty()) return "/" + path;
      return node_namespace_ + "/" + path;
    }

    std::shared_ptr<Callbacks> callbacks_;
    std::string node_name_;
    std::string node_namespace_;
    std::shared_ptr<void> event_subscription_;
  };
} // namespace lwrcl

namespace rclcpp
{
  using ParameterCallbackHandle = ::lwrcl::ParameterCallbackHandle;
  using ParameterEventCallbackHandle = ::lwrcl::ParameterEventCallbackHandle;
  using ParameterEventHandler = ::lwrcl::ParameterEventHandler;
} // namespace rclcpp
#endif

#endif // RCLCPP__PARAMETER_EVENT_HANDLER_HPP_
