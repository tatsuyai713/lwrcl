#pragma once

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <type_traits>
#include <vector>
#include "core/callback_group.hpp"
#ifndef LWRCL_ZENOH_PICO
#include "core/graph.hpp"
#endif
#include "qos.hpp"
#include "core/entity_owner.hpp"
#include "timer.hpp"

// rmw_request_id_t of rmw/types.h, for service callbacks that take the request header.
struct rmw_request_id_t
{
  int8_t writer_guid[16];
  int64_t sequence_number;
};

namespace lwrcl::core
{
  template <class Node, template<class> class Service, template<class> class Client>
  class NodeEntities
  {
  public:
    template <typename T>
    std::shared_ptr<Service<T>> create_service(
        const std::string &service_name,
        std::function<void(std::shared_ptr<typename T::Request>, std::shared_ptr<typename T::Response>)>
            callback_function)
    {
      auto &self = static_cast<Node &>(*this);
      std::string resolved = self.resolve_service_name(service_name);
      auto &node = ::lwrcl::detail::entity_owner(self);
      auto service = node.template make_transport_service<T>(resolved, std::move(callback_function));
      {
        std::lock_guard<std::mutex> lock(node.entity_list_mutex_);
        node.service_list_.push_front(service);
      }
      return service;
    }

    // create_service<T>(name, callback[, qos[, group]]): rclcpp's signature. The QoS and the group
    // are accepted (see CallbackGroup).
    template <typename T, typename CallbackT, typename... Args>
    std::shared_ptr<Service<T>> create_service(
        const std::string &service_name, CallbackT &&callback_function, Args &&...)
    {
      using Request = typename T::Request;
      using Response = typename T::Response;
      using Callback = typename std::decay<CallbackT>::type;
      std::function<void(std::shared_ptr<Request>, std::shared_ptr<Response>)> callback;
      if constexpr (std::is_invocable_v<Callback &, std::shared_ptr<Request>, std::shared_ptr<Response>>)
      {
        callback = [callback = Callback(std::forward<CallbackT>(callback_function))](
                       std::shared_ptr<Request> request, std::shared_ptr<Response> response) mutable {
          callback(request, response);
        };
      }
      else if constexpr (std::is_invocable_v<Callback &, std::shared_ptr<rmw_request_id_t>, std::shared_ptr<Request>>)
      {
        // rclcpp's deferred-response form: the response goes out with Service::send_response().
        // Only backends whose Node has the deferred make_transport_service() support it.
        auto &self = static_cast<Node &>(*this);
        std::string resolved = self.resolve_service_name(service_name);
        auto &node = ::lwrcl::detail::entity_owner(self);
        auto service = node.template make_transport_service<T>(resolved,
            std::function<void(std::shared_ptr<rmw_request_id_t>, std::shared_ptr<Request>)>(
                Callback(std::forward<CallbackT>(callback_function))));
        {
          std::lock_guard<std::mutex> lock(node.entity_list_mutex_);
          node.service_list_.push_front(service);
        }
        return service;
      }
      else
      {
        // rclcpp also accepts (const std::shared_ptr<rmw_request_id_t>, request, response).
        static_assert(std::is_invocable_v<Callback &, std::shared_ptr<rmw_request_id_t>, std::shared_ptr<Request>,
                                          std::shared_ptr<Response>>,
                      "Unsupported service callback signature");
        callback = [callback = Callback(std::forward<CallbackT>(callback_function))](
                       std::shared_ptr<Request> request, std::shared_ptr<Response> response) mutable {
          callback(std::make_shared<rmw_request_id_t>(), request, response);
        };
      }
      return create_service<T>(service_name, std::move(callback));
    }

    template <typename T>
    std::shared_ptr<Client<T>> create_client(const std::string &service_name)
    {
      auto &self = static_cast<Node &>(*this);
      std::string resolved = self.resolve_service_name(service_name);
      auto &node = ::lwrcl::detail::entity_owner(self);
      auto client = node.template make_transport_client<T>(resolved);
      {
        std::lock_guard<std::mutex> lock(node.entity_list_mutex_);
        node.client_list_.push_front(client);
      }
      return client;
    }

    template <typename T, typename... Args>
    std::shared_ptr<Client<T>> create_client(const std::string &service_name, const QoS &, Args &&...)
    {
      return create_client<T>(service_name);
    }

    template <typename Rep, typename Period>
    std::shared_ptr<TimerBase> create_timer(
        std::chrono::duration<Rep, Period> period, std::function<void()> callback_function)
    {
      auto &node = ::lwrcl::detail::entity_owner(static_cast<Node &>(*this));
      return add_timer(std::make_shared<TimerBase>(
          Duration(period), std::move(callback_function), node.callback_mutex_, *node.clock_));
    }

    // create_timer(period, callback[, group]) as rclcpp (the node clock drives it). The callback
    // may take no argument or a TimerBase &.
    template <typename Rep, typename Period, typename CallbackT>
    std::shared_ptr<TimerBase> create_timer(
        std::chrono::duration<Rep, Period> period, CallbackT &&callback_function,
        CallbackGroup::SharedPtr group = nullptr, bool autostart = true)
    {
      auto &node = ::lwrcl::detail::entity_owner(static_cast<Node &>(*this));
      group = node.lwrcl_entity_group(group);
      auto holder = std::make_shared<std::weak_ptr<TimerBase>>();
      auto timer = std::make_shared<TimerBase>(
          Duration(period), wrap_timer_callback(std::forward<CallbackT>(callback_function), holder),
          ::lwrcl::detail::group_mutex(group, node.callback_mutex_), *node.clock_);
      // Set before the timer is registered: an executor thread may run it right after.
      *holder = timer;
      timer->lwrcl_set_callback_group(group);
      if (!autostart) timer->cancel();
      return add_timer(std::move(timer));
    }

    template <typename Rep, typename Period>
    std::shared_ptr<TimerBase> create_wall_timer(
        std::chrono::duration<Rep, Period> period, std::function<void()> callback_function)
    {
      auto &node = ::lwrcl::detail::entity_owner(static_cast<Node &>(*this));
      return add_timer(std::make_shared<TimerBase>(
          Duration(period), std::move(callback_function), node.callback_mutex_, Clock::ClockType::STEADY_TIME));
    }

    // create_wall_timer(period, callback[, group[, autostart]]) as rclcpp.
    template <typename Rep, typename Period, typename CallbackT>
    std::shared_ptr<TimerBase> create_wall_timer(
        std::chrono::duration<Rep, Period> period, CallbackT &&callback_function,
        CallbackGroup::SharedPtr group = nullptr, bool autostart = true)
    {
      auto &node = ::lwrcl::detail::entity_owner(static_cast<Node &>(*this));
      group = node.lwrcl_entity_group(group);
      auto holder = std::make_shared<std::weak_ptr<TimerBase>>();
      auto timer = std::make_shared<TimerBase>(
          Duration(period), wrap_timer_callback(std::forward<CallbackT>(callback_function), holder),
          ::lwrcl::detail::group_mutex(group, node.callback_mutex_), Clock::ClockType::STEADY_TIME);
      // Set (and cancelled) before the timer is registered: an executor thread may run it right after.
      *holder = timer;
      timer->lwrcl_set_callback_group(group);
      if (!autostart) timer->cancel();
      return add_timer(std::move(timer));
    }

    // rclcpp::Node::create_callback_group(). See CallbackGroup for how groups are executed.
    CallbackGroup::SharedPtr create_callback_group(
        CallbackGroupType group_type, bool automatically_add_to_executor_with_node = true)
    {
      // Sub-nodes (create_sub_node): the groups belong to the node that runs the entities.
      auto &owner = ::lwrcl::detail::entity_owner(static_cast<Node &>(*this));
      if (&owner != &static_cast<Node &>(*this)) return owner.create_callback_group(group_type, automatically_add_to_executor_with_node);
      auto group = std::make_shared<CallbackGroup>(group_type, automatically_add_to_executor_with_node);
      std::lock_guard<std::mutex> lock(lwrcl_groups_mutex_);
      // As rclcpp: a group created for a node that is in an executor joins that executor.
      if (automatically_add_to_executor_with_node && lwrcl_associated_with_executor_.load())
        group->get_associated_with_executor_atomic().store(true);
      lwrcl_groups_.erase(std::remove_if(lwrcl_groups_.begin(), lwrcl_groups_.end(),
                                         [](const CallbackGroup::WeakPtr &w) { return w.expired(); }),
                          lwrcl_groups_.end());
      lwrcl_groups_.push_back(group);
      return group;
    }

    // rclcpp::Node::get_default_callback_group(): MutuallyExclusive; its callbacks share the
    // node's mutex.
    CallbackGroup::SharedPtr get_default_callback_group()
    {
      auto &owner = ::lwrcl::detail::entity_owner(static_cast<Node &>(*this));
      if (&owner != &static_cast<Node &>(*this)) return owner.get_default_callback_group();
      std::lock_guard<std::mutex> lock(lwrcl_groups_mutex_);
      return default_group_locked();
    }

    // rclcpp::Node::for_each_callback_group(): the default group first, then the created ones.
    template <typename Function>
    void for_each_callback_group(const Function &func)
    {
      for (const auto &weak : lwrcl_callback_groups())
      {
        if (auto group = weak.lock()) func(group);
      }
    }

    // rclcpp::node_interfaces::NodeBaseInterface: whether the node was added to an executor.
    std::atomic_bool &get_associated_with_executor_atomic() { return lwrcl_associated_with_executor_; }
    bool callback_group_in_node(const CallbackGroup::SharedPtr &group) { return lwrcl_has_callback_group(group); }

    // LWRCL internals used by the executors.
    std::vector<CallbackGroup::WeakPtr> lwrcl_callback_groups()
    {
      std::lock_guard<std::mutex> lock(lwrcl_groups_mutex_);
      std::vector<CallbackGroup::WeakPtr> result;
      result.reserve(lwrcl_groups_.size() + 1);
      result.push_back(default_group_locked());
      for (const auto &weak : lwrcl_groups_)
      {
        if (!weak.expired()) result.push_back(weak);
      }
      return result;
    }
    bool lwrcl_has_callback_group(const CallbackGroup::SharedPtr &group)
    {
      if (!group) return false;
      std::lock_guard<std::mutex> lock(lwrcl_groups_mutex_);
      if (group == default_group_) return true;
      for (const auto &weak : lwrcl_groups_)
      {
        if (weak.lock() == group) return true;
      }
      return false;
    }

#ifndef LWRCL_ZENOH_PICO
    // Graph queries. This default answers from the entities of this process (core/graph.hpp) plus
    // the matched-subscriber counts of local publishers; backends with discovery data (Zenoh,
    // Native) hide these with their own versions that also see other processes.
    size_t count_publishers(const std::string &topic_name) const
    {
      const auto &node = static_cast<const Node &>(*this);
      return LocalGraph::instance().count(EndpointKind::Publisher, node.resolve_topic_name(topic_name));
    }

    size_t count_subscribers(const std::string &topic_name) const
    {
      const auto &node = static_cast<const Node &>(*this);
      return LocalGraph::instance().count_subscribers_best_effort(node.resolve_topic_name(topic_name));
    }

    std::map<std::string, std::vector<std::string>> get_topic_names_and_types() const
    {
      return LocalGraph::instance().topic_names_and_types();
    }

    std::vector<std::string> get_node_names() const
    {
      return LocalGraph::instance().node_names();
    }
#endif

    // LWRCL: the group an entity is created in: nullptr for the node's default group (the hot
    // path: no group checks), otherwise the given group (counted in its size()).
    CallbackGroup::SharedPtr lwrcl_entity_group(const CallbackGroup::SharedPtr &group)
    {
      std::lock_guard<std::mutex> lock(lwrcl_groups_mutex_);
      auto &defaults = default_group_locked();
      if (!group || group == defaults)
      {
        defaults->lwrcl_count_entity();
        return nullptr;
      }
      group->lwrcl_count_entity();
      return group;
    }

  private:
    const CallbackGroup::SharedPtr &default_group_locked()
    {
      if (!default_group_) default_group_ = std::make_shared<CallbackGroup>(CallbackGroupType::MutuallyExclusive);
      return default_group_;
    }
    std::mutex lwrcl_groups_mutex_;
    CallbackGroup::SharedPtr default_group_;
    std::vector<CallbackGroup::WeakPtr> lwrcl_groups_;
    std::atomic_bool lwrcl_associated_with_executor_{false};

    // Makes a fully set-up timer visible to the node's spin loop and executors.
    std::shared_ptr<TimerBase> add_timer(std::shared_ptr<TimerBase> timer)
    {
      auto &node = ::lwrcl::detail::entity_owner(static_cast<Node &>(*this));
      {
        std::lock_guard<std::mutex> lock(node.timer_list_mutex_);
        node.timer_list_.push_front(timer);
        node.entity_generation_.fetch_add(1, std::memory_order_acq_rel);
      }
      node.notify_spin_wakeup();
      return timer;
    }

    template <typename CallbackT>
    static std::function<void()> wrap_timer_callback(
        CallbackT &&callback_function, const std::shared_ptr<std::weak_ptr<TimerBase>> &holder)
    {
      using Callback = typename std::decay<CallbackT>::type;
      if constexpr (std::is_invocable_v<Callback &>)
      {
        (void)holder;
        return [callback = Callback(std::forward<CallbackT>(callback_function))]() mutable { callback(); };
      }
      else
      {
        static_assert(std::is_invocable_v<Callback &, TimerBase &>,
                      "Timer callbacks take no argument or a TimerBase &");
        return [callback = Callback(std::forward<CallbackT>(callback_function)), holder]() mutable {
          if (auto timer = holder->lock()) callback(*timer);
        };
      }
    }
  };
} // namespace lwrcl::core
