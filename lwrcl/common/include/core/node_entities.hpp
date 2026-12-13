#pragma once

#include "qos.hpp"
#include "timer.hpp"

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
      auto &node = static_cast<Node &>(*this);
      std::string resolved = node.resolve_service_name(service_name);
      auto service = node.template make_transport_service<T>(resolved, std::move(callback_function));
      {
        std::lock_guard<std::mutex> lock(node.entity_list_mutex_);
        node.service_list_.push_front(service);
      }
      return service;
    }

    template <typename T, typename CallbackT, typename... Args>
    std::shared_ptr<Service<T>> create_service(
        const std::string &service_name, CallbackT &&callback_function, Args &&...)
    {
      using Request = typename T::Request;
      using Response = typename T::Response;
      using Callback = typename std::decay<CallbackT>::type;
      std::function<void(std::shared_ptr<Request>, std::shared_ptr<Response>)> callback =
          [callback = Callback(std::forward<CallbackT>(callback_function))](
              std::shared_ptr<Request> request, std::shared_ptr<Response> response) mutable {
            callback(request, response);
          };
      return create_service<T>(service_name, std::move(callback));
    }

    template <typename T>
    std::shared_ptr<Client<T>> create_client(const std::string &service_name)
    {
      auto &node = static_cast<Node &>(*this);
      std::string resolved = node.resolve_service_name(service_name);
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
      auto &node = static_cast<Node &>(*this);
      auto timer = std::make_shared<TimerBase>(
          Duration(period), std::move(callback_function), node.callback_mutex_, *node.clock_);
      {
        std::lock_guard<std::mutex> lock(node.timer_list_mutex_);
        node.timer_list_.push_front(timer);
        node.entity_generation_.fetch_add(1, std::memory_order_acq_rel);
      }
      node.notify_spin_wakeup();
      return timer;
    }

    template <typename Rep, typename Period, typename CallbackT, typename... Args>
    std::shared_ptr<TimerBase> create_timer(
        std::chrono::duration<Rep, Period> period, CallbackT &&callback_function, Args &&...)
    {
      using Callback = typename std::decay<CallbackT>::type;
      std::function<void()> callback = [callback = Callback(std::forward<CallbackT>(callback_function))]() mutable {
        callback();
      };
      return create_timer(period, std::move(callback));
    }

    template <typename Rep, typename Period>
    std::shared_ptr<TimerBase> create_wall_timer(
        std::chrono::duration<Rep, Period> period, std::function<void()> callback_function)
    {
      auto &node = static_cast<Node &>(*this);
      auto timer = std::make_shared<TimerBase>(
          Duration(period), std::move(callback_function), node.callback_mutex_, Clock::ClockType::STEADY_TIME);
      {
        std::lock_guard<std::mutex> lock(node.timer_list_mutex_);
        node.timer_list_.push_front(timer);
        node.entity_generation_.fetch_add(1, std::memory_order_acq_rel);
      }
      node.notify_spin_wakeup();
      return timer;
    }

    template <typename Rep, typename Period, typename CallbackT, typename... Args>
    std::shared_ptr<TimerBase> create_wall_timer(
        std::chrono::duration<Rep, Period> period, CallbackT &&callback_function, Args &&...)
    {
      using Callback = typename std::decay<CallbackT>::type;
      std::function<void()> callback = [callback = Callback(std::forward<CallbackT>(callback_function))]() mutable {
        callback();
      };
      return create_wall_timer(period, std::move(callback));
    }
  };
} // namespace lwrcl::core
