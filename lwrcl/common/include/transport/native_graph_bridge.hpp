#pragma once

// core/native_graph.hpp implemented with the Native transport: the nodes of a Zenoh program whose
// context names a Native IPC graph (see rclcpp/context.hpp). Included at the end of the Zenoh
// lwrcl.hpp when LWRCL_HAS_NATIVE_GRAPHS is defined (Linux, CycloneDDS-generated message types).

#include <dds/topic/TopicTraits.hpp>
#ifdef LWRCL_NATIVE_RUNTIME
#define LWRCL_NATIVE_GRAPH_BRIDGE_KEEP_RUNTIME 1
#else
#define LWRCL_NATIVE_RUNTIME 1
#endif
#include "transport/native.hpp"
#include "transport/idl.hpp"
#ifndef LWRCL_NATIVE_GRAPH_BRIDGE_KEEP_RUNTIME
#undef LWRCL_NATIVE_RUNTIME
#endif
#undef LWRCL_NATIVE_GRAPH_BRIDGE_KEEP_RUNTIME
#include "core/native_graph.hpp"

namespace lwrcl::detail
{
  class NativeGraphNode final : public NativeGraph
  {
  public:
    explicit NativeGraphNode(std::shared_ptr<native::Context> context)
        : context_(context), node_(std::make_shared<native::Node>(std::move(context)))
    {
    }
    // As the Native Node: after a wake that only signalled local work, run the queued samples
    // without reading the IPC sockets.
    bool dispatch() override
    {
      return node_->dispatch(wake_only_.exchange(false, std::memory_order_relaxed)) != 0;
    }
    bool dispatch_one() override
    {
      wake_only_.store(false, std::memory_order_relaxed);
      return node_->spin_one();
    }
    void wait(std::chrono::nanoseconds timeout) override
    {
      if (timeout <= std::chrono::nanoseconds::zero()) return;
      bool wake_only = false;
      if (node_->wait_set().wait(std::chrono::ceil<std::chrono::milliseconds>(timeout), &wake_only).kind() ==
          WaitResultKind::Error)
        native::checked(-1, "epoll_wait");
      wake_only_.store(wake_only, std::memory_order_relaxed);
    }
    void notify() override { node_->wait_set().notify(); }
    native::Node &node() { return *node_; }

  private:
    std::shared_ptr<native::Context> context_;
    std::shared_ptr<native::Node> node_;
    std::atomic<bool> wake_only_{false};
  };

  template <class T>
  class NativeLoanImpl final : public NativeLoan<T>
  {
  public:
    native::Loan<T> loan;
    T &get() override { return loan.get(); }
    bool is_loaned() const override { return loan.is_loaned(); }
  };

  template <class T>
  class NativePublisherImpl final : public NativePublisher<T>
  {
    std::shared_ptr<inprocess::Publisher<T>> publisher_;

  public:
    explicit NativePublisherImpl(std::shared_ptr<inprocess::Publisher<T>> publisher)
        : publisher_(std::move(publisher))
    {
    }
    void publish(std::shared_ptr<const T> message) override { publisher_->publish(std::move(message)); }
    void publish(std::unique_ptr<T> message) override { publisher_->publish(std::move(message)); }
    void publish(std::unique_ptr<NativeLoan<T>> loan) override
    {
      publisher_->publish(std::move(static_cast<NativeLoanImpl<T> &>(*loan).loan));
    }
    std::unique_ptr<NativeLoan<T>> borrow() override { return std::make_unique<NativeLoanImpl<T>>(); }
    bool can_loan_messages() const override { return publisher_->can_loan_messages(); }
    int32_t subscription_count() const override { return publisher_->get_subscription_count(); }
  };

  template <class T>
  class NativeSubscriptionImpl final : public NativeSubscription<T>
  {
    std::shared_ptr<inprocess::Subscription<T>> subscription_;

  public:
    explicit NativeSubscriptionImpl(std::shared_ptr<inprocess::Subscription<T>> subscription)
        : subscription_(std::move(subscription))
    {
    }
    int32_t publisher_count() const override { return subscription_->get_publisher_count(); }
    bool has_message() override { return subscription_->has_message(); }
    bool take(T &message, MessageInfo &info) override { return subscription_->take(message, info); }
  };

  template <class T>
  std::shared_ptr<NativePublisher<T>> make_native_publisher(NativeGraph &graph, const std::string &topic,
                                                            const QoS &qos)
  {
    return std::make_shared<NativePublisherImpl<T>>(
        static_cast<NativeGraphNode &>(graph).node().template create_publisher<T>(topic, qos));
  }

  template <class T, class Callback>
  std::shared_ptr<NativeSubscription<T>> make_native_subscription(
      NativeGraph &graph, const std::string &topic, const QoS &qos, Callback &&callback,
      std::shared_ptr<CallbackGroup> group, std::shared_ptr<std::mutex> mutex)
  {
    return std::make_shared<NativeSubscriptionImpl<T>>(
        static_cast<NativeGraphNode &>(graph).node().template create_subscription<T>(
            topic, qos, std::forward<Callback>(callback), std::move(group), std::move(mutex)));
  }
} // namespace lwrcl::detail
