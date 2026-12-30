#pragma once

// Nodes of a Zenoh program on a Native IPC graph (rclcpp: a node whose NodeOptions::context() names
// an enclave, see rclcpp/context.hpp). The Zenoh Node, Publisher, Subscription and LoanedMessage
// hold these interfaces; transport/native_graph_bridge.hpp implements them with the Native transport
// (Linux, built with the CycloneDDS-generated message types). Only the interfaces are here, so the
// Zenoh headers keep their layout whether or not a translation unit includes the bridge.

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <type_traits>
#include <utility>

#include "callback_helpers.hpp"
#include "core/callback_group.hpp"
#include "core/subscription_types.hpp"
#include "qos.hpp"

namespace lwrcl::detail
{
  // The Native graph of one node: its dispatch, its wait and the wakeup of that wait.
  class NativeGraph
  {
  public:
    virtual ~NativeGraph() = default;
    // Runs the callbacks that are ready (at most one sample per subscription). True if any ran.
    virtual bool dispatch() = 0;
    virtual bool dispatch_one() = 0;
    // Waits up to timeout for a sample or notify().
    virtual void wait(std::chrono::nanoseconds timeout) = 0;
    virtual void notify() = 0;
  };

  template <class T>
  class NativeLoan
  {
  public:
    virtual ~NativeLoan() = default;
    virtual T &get() = 0;
    // True when the sample is written straight into shared memory.
    virtual bool is_loaned() const = 0;
  };

  template <class T>
  class NativePublisher
  {
  public:
    virtual ~NativePublisher() = default;
    virtual void publish(std::shared_ptr<const T> message) = 0;
    virtual void publish(std::unique_ptr<T> message) = 0;
    virtual void publish(std::unique_ptr<NativeLoan<T>> loan) = 0;
    virtual std::unique_ptr<NativeLoan<T>> borrow() = 0;
    virtual bool can_loan_messages() const = 0;
    virtual int32_t subscription_count() const = 0;
  };

  template <class T>
  class NativeSubscription
  {
  public:
    virtual ~NativeSubscription() = default;
    virtual int32_t publisher_count() const = 0;
    virtual bool has_message() = 0;
    virtual bool take(T &message, MessageInfo &info) = 0;
  };

  // Types a node on a Native IPC graph can carry: the generated message types, whose Serialization
  // writes into a sized buffer and reads from one (what the Native transport uses). A hand-written
  // Serialization that offers only serialize_to_vector keeps such a type on Zenoh only.
  template <class T, class = void>
  inline constexpr bool native_graph_type = false;
  template <class T>
  inline constexpr bool native_graph_type<
      T, std::void_t<typename T::SharedPtr, typename T::ConstSharedPtr,
                     decltype(::lwrcl::Serialization<T>::serialized_size(std::declval<const T &>())),
                     decltype(::lwrcl::Serialization<T>::serialize_into(std::declval<const T &>(),
                                                                         std::declval<char *>(), size_t{})),
                     decltype(::lwrcl::Serialization<T>::deserialize_from_buffer(
                         std::declval<const uint8_t *>(), size_t{}, std::declval<T *>()))>> =
      !std::is_same_v<T, SerializedMessage>;

  // Defined by the library when it is built with the Native transport (else it throws).
  std::shared_ptr<NativeGraph> make_native_graph(const std::string &enclave, size_t domain_id);

  // Defined in transport/native_graph_bridge.hpp.
  template <class T>
  std::shared_ptr<NativePublisher<T>> make_native_publisher(NativeGraph &graph, const std::string &topic,
                                                            const QoS &qos);
  template <class T, class Callback>
  std::shared_ptr<NativeSubscription<T>> make_native_subscription(
      NativeGraph &graph, const std::string &topic, const QoS &qos, Callback &&callback,
      std::shared_ptr<CallbackGroup> group, std::shared_ptr<std::mutex> mutex);

} // namespace lwrcl::detail
