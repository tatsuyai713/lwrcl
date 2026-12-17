#pragma once

#include <atomic>
#include <mutex>
#include <string>
#include "callback_helpers.hpp"
#include "qos.hpp"

namespace lwrcl::core
{
  // The transport constructs fully attached endpoints. Only then expose them
  // to the executor, and wake it after releasing the entity list lock.
  template <class Node, template<class> class Publisher, template<class> class Subscription>
  class NodeTopics
  {
  public:
    template <typename T>
    std::shared_ptr<Publisher<T>> create_publisher(const std::string &topic, const uint16_t &depth)
    {
      return create_publisher<T>(topic, QoS(depth));
    }

    template <typename T>
    std::shared_ptr<Publisher<T>> create_publisher(const std::string &topic, const QoS &qos)
    {
      auto &node = static_cast<Node &>(*this);
      auto publisher = node.template make_transport_publisher<T>(node.resolve_topic_name(topic), qos);
      std::lock_guard<decltype(node.entity_list_mutex_)> lock(node.entity_list_mutex_);
      node.publisher_list_.push_front(publisher);
      return publisher;
    }

  protected:
    template <typename T, typename Callback>
    std::shared_ptr<Subscription<T>> register_subscription(
        const std::string &topic, const QoS &qos, Callback &&callback)
    {
      auto &node = static_cast<Node &>(*this);
      auto subscription = node.template make_transport_subscription<T>(
          node.resolve_topic_name(topic), qos, std::forward<Callback>(callback));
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
        const std::string &topic, const uint16_t &depth,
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
      (void)sizeof...(args);
      auto callback = detail::make_subscription_callback<T>(std::forward<CallbackT>(callback_function));
      return create_subscription<T>(topic, qos, std::move(callback));
    }

    template <typename T, typename CallbackT, typename... Args>
    std::shared_ptr<Subscription<T>> create_subscription(
        const std::string &topic, const uint16_t &depth, CallbackT &&callback_function, Args &&...args)
    {
      return create_subscription<T>(
          topic, QoS(depth), std::forward<CallbackT>(callback_function), std::forward<Args>(args)...);
    }

    template <typename T>
    std::shared_ptr<Subscription<T>> create_subscription(
        const std::string &topic, const uint16_t &depth,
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
