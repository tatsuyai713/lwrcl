#pragma once

#include <atomic>
#include <mutex>
#include "core/platform_mutex.hpp"
#include <string>
#include <type_traits>
#include "callback_helpers.hpp"
#include "core/callback_group.hpp"
#include "qos.hpp"
#include "core/entity_owner.hpp"
#include "core/graph_types.hpp"

namespace lwrcl::core
{
  namespace detail
  {
    template <class Entity, class = void>
    struct takes_callback_group : std::false_type
    {
    };
    template <class Entity>
    struct takes_callback_group<Entity, std::void_t<decltype(std::declval<Entity &>().lwrcl_set_callback_group(
                                            std::shared_ptr<CallbackGroup>(), std::shared_ptr<PlatformMutex>()))>>
        : std::true_type
    {
    };

    // Nodes that may be on a Native IPC graph (the Zenoh Node, see core/native_graph.hpp).
    template <class Node, class = void>
    struct has_native_graph : std::false_type
    {
    };
    template <class Node>
    struct has_native_graph<Node, std::void_t<decltype(std::declval<const Node &>().lwrcl_native_graph())>>
        : std::true_type
    {
    };

    // Standalone in-process nodes have no graph. Only the directory-backed
    // implementations expose an endpoint registration hook.
    template <class Node, class = void>
    struct registers_topics : std::false_type {};
    template <class Node>
    struct registers_topics<Node, std::void_t<decltype(std::declval<const Node &>().lwrcl_graph_node())>>
        : std::true_type {};
  } // namespace detail

  // The transport constructs fully attached endpoints. Only then expose them
  // to the executor, and wake it after releasing the entity list lock.
  template <class Node, template<class> class Publisher, template<class> class Subscription>
  class NodeTopics
  {
  public:
    template <typename T>
    std::shared_ptr<Publisher<T>> create_publisher(const std::string &topic, size_t depth)
    {
      return create_publisher<T>(topic, QoS(depth));
    }

    template <typename T>
    std::shared_ptr<Publisher<T>> create_publisher(const std::string &topic, const QoS &qos)
    {
      auto &self = static_cast<Node &>(*this);
      const std::string resolved = self.resolve_topic_name(topic);
      auto &node = ::lwrcl::detail::entity_owner(self);
      auto publisher = node.template make_transport_publisher<T>(resolved, qos);
      if constexpr (detail::registers_topics<Node>::value)
        node.template record_endpoint<T>(EndpointKind::Publisher, resolved, publisher);
      std::lock_guard<decltype(node.entity_list_mutex_)> lock(node.entity_list_mutex_);
      node.publisher_list_.push_front(publisher);
      return publisher;
    }

  protected:
    // group: the subscription's callback group (nullptr: the node's default group); mutex: what
    // its callback locks (the group's, the node's or none). Both are handed to transports whose
    // subscriptions take them (lwrcl_set_callback_group) before the subscription is visible to
    // the executor; other transports keep running the callback under the node's mutex.
    template <typename T, typename Callback>
    std::shared_ptr<Subscription<T>> register_subscription(
        const std::string &topic, const QoS &qos, Callback &&callback,
        const std::shared_ptr<CallbackGroup> &group = nullptr, const std::shared_ptr<PlatformMutex> &mutex = nullptr,
        bool set_group = false)
    {
      auto &self = static_cast<Node &>(*this);
      const std::string resolved = self.resolve_topic_name(topic);
      auto &node = ::lwrcl::detail::entity_owner(self);
      auto subscription = node.template make_transport_subscription<T>(
          resolved, qos, std::forward<Callback>(callback));
      if constexpr (detail::takes_callback_group<Subscription<T>>::value)
      {
        if (set_group) subscription->lwrcl_set_callback_group(group, mutex);
      }
      if constexpr (detail::registers_topics<Node>::value)
        node.template record_endpoint<T>(EndpointKind::Subscription, resolved, subscription);
      {
        std::lock_guard<decltype(node.entity_list_mutex_)> lock(node.entity_list_mutex_);
        node.subscription_list_.push_front(subscription);
        node.entity_generation_.fetch_add(1, std::memory_order_acq_rel);
      }
      node.notify_spin_wakeup();
      return subscription;
    }
  };

  // Middleware subscriptions accept a mutable shared pointer. Preserve the
  // public overloads while adapting other callback shapes only once.
  template <class Node, template<class> class Publisher, template<class> class Subscription>
  class MiddlewareTopics : public NodeTopics<Node, Publisher, Subscription>
  {
  public:
    using NodeTopics<Node, Publisher, Subscription>::create_publisher;

    template <typename T, typename... Args>
    std::shared_ptr<Publisher<T>> create_publisher(const std::string &topic, const QoS &qos, Args &&...)
    {
      return NodeTopics<Node, Publisher, Subscription>::template create_publisher<T>(topic, qos);
    }

    template <typename T>
    std::shared_ptr<Subscription<T>> create_subscription(
        const std::string &topic, size_t depth,
        std::function<void(std::shared_ptr<T>)> callback_function)
    {
      return create_subscription<T>(topic, QoS(depth), std::move(callback_function));
    }

    template <typename T>
    std::shared_ptr<Subscription<T>> create_subscription(
        const std::string &topic, const QoS &qos,
        std::function<void(std::shared_ptr<T>)> callback_function)
    {
      return this->template register_subscription<T>(topic, qos, std::move(callback_function));
    }

    template <typename T, typename CallbackT, typename... Args>
    std::shared_ptr<Subscription<T>> create_subscription(
        const std::string &topic, const QoS &qos, CallbackT &&callback_function, Args &&...args)
    {
      if constexpr (detail::has_native_graph<Node>::value &&
                    !::lwrcl::detail::serialized_callback_v<std::decay_t<CallbackT>>)
      {
        // A node on a Native IPC graph: the Native subscription takes the callback as it is.
        auto &self = static_cast<Node &>(*this);
        auto &node = ::lwrcl::detail::entity_owner(self);
        if (node.lwrcl_native_graph())
          return self.template lwrcl_native_subscription<T>(topic, qos, std::forward<CallbackT>(callback_function),
                                                            ::lwrcl::detail::group_of(args...));
      }
      auto callback = ::lwrcl::detail::make_subscription_callback<T>(std::forward<CallbackT>(callback_function));
      auto group = ::lwrcl::detail::group_of(args...);
      if (!group) return create_subscription<T>(topic, qos, std::move(callback));
      // SubscriptionOptions::callback_group: the subscription follows the group (see CallbackGroup).
      auto &node = ::lwrcl::detail::entity_owner(static_cast<Node &>(*this));
      group = node.lwrcl_entity_group(group);
      if (!group) return create_subscription<T>(topic, qos, std::move(callback));
      return this->template register_subscription<T>(topic, qos, std::move(callback), group,
                                                     group->lwrcl_callback_mutex(), true);
    }

    template <typename T, typename CallbackT, typename... Args>
    std::shared_ptr<Subscription<T>> create_subscription(
        const std::string &topic, size_t depth, CallbackT &&callback_function, Args &&...args)
    {
      return create_subscription<T>(
          topic, QoS(depth), std::forward<CallbackT>(callback_function), std::forward<Args>(args)...);
    }

    template <typename T>
    std::shared_ptr<Subscription<T>> create_subscription(
        const std::string &topic, size_t depth,
        std::function<void(const T &)> callback_function)
    {
      return create_subscription<T>(topic, QoS(depth), std::move(callback_function));
    }

    template <typename T>
    std::shared_ptr<Subscription<T>> create_subscription(
        const std::string &topic, const QoS &qos,
        std::function<void(const T &)> callback_function)
    {
      auto wrapped = [cb = std::move(callback_function)](std::shared_ptr<T> msg) {
        if (cb && msg) cb(*msg);
      };
      return create_subscription<T>(topic, qos, std::function<void(std::shared_ptr<T>)>(std::move(wrapped)));
    }
  };
} // namespace lwrcl::core
