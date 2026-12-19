// rclcpp_lifecycle::LifecyclePublisher (ROS 2 Jazzy API). Header-only.
//
// As rclcpp: a publisher of a LifecycleNode that publishes only while it is activated (the node
// activates it in LifecycleNode::on_activate() and deactivates it in on_deactivate()). A message
// published while it is inactive is dropped and logs, once per activation cycle,
//   [WARN] [LifecyclePublisher]: Trying to publish message on the topic '<topic>', but the publisher is not activated
// Difference from rclcpp: it wraps an rclcpp::Publisher instead of deriving from it, so a
// LifecyclePublisher<T>::SharedPtr does not convert to rclcpp::Publisher<T>::SharedPtr. Its publish
// overloads and the usual accessors (get_topic_name, get_subscription_count, ...) are the same.
#ifndef RCLCPP_LIFECYCLE__LIFECYCLE_PUBLISHER_HPP_
#define RCLCPP_LIFECYCLE__LIFECYCLE_PUBLISHER_HPP_

#include <memory>
#include <string>
#include <type_traits>
#include <utility>

#include "rclcpp/publisher.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/managed_entity.hpp"

namespace rclcpp_lifecycle
{
template <typename MessageT, typename Alloc = std::allocator<void>>
class LifecyclePublisher : public SimpleManagedEntity
{
  using PublisherT = rclcpp::Publisher<MessageT>;

public:
  RCLCPP_SMART_PTR_DEFINITIONS(LifecyclePublisher)
  using ROSMessageType = MessageT;
  using MessageUniquePtr = std::unique_ptr<MessageT>;

  // Made by LifecycleNode::create_publisher().
  explicit LifecyclePublisher(std::shared_ptr<PublisherT> publisher)
      : publisher_(std::move(publisher)), topic_name_(publisher_->get_topic_name()),
        logger_(rclcpp::get_logger("LifecyclePublisher"))
  {
  }
  ~LifecyclePublisher() {}

  void publish(std::unique_ptr<MessageT> msg)
  {
    if (!this->is_activated())
    {
      log_publisher_not_enabled();
      return;
    }
    publisher_->publish(std::move(msg));
  }

  void publish(const MessageT &msg)
  {
    if (!this->is_activated())
    {
      log_publisher_not_enabled();
      return;
    }
    publisher_->publish(msg);
  }

  // The other publish overloads of the publisher (loaned and serialized messages).
  template <typename M,
            typename = std::enable_if_t<!std::is_same<std::decay_t<M>, MessageT>::value &&
                                        !std::is_same<std::decay_t<M>, std::unique_ptr<MessageT>>::value>>
  auto publish(M &&msg) -> decltype(std::declval<PublisherT &>().publish(std::forward<M>(msg)), void())
  {
    if (!this->is_activated())
    {
      log_publisher_not_enabled();
      return;
    }
    publisher_->publish(std::forward<M>(msg));
  }

  void on_activate() override
  {
    SimpleManagedEntity::on_activate();
    should_log_ = true;
  }

  const char *get_topic_name() const { return topic_name_.c_str(); }
  // Only instantiated when used, so a backend without one of them still compiles.
  auto get_subscription_count() const { return publisher_->get_subscription_count(); }
  auto get_intra_process_subscription_count() const { return publisher_->get_intra_process_subscription_count(); }
  auto get_actual_qos() const { return publisher_->get_actual_qos(); }
  auto can_loan_messages() const { return publisher_->can_loan_messages(); }
  auto borrow_loaned_message() { return publisher_->borrow_loaned_message(); }
  auto assert_liveliness() const { return publisher_->assert_liveliness(); }
  template <typename... Args>
  auto wait_for_all_acked(Args &&...args) const
  {
    return publisher_->wait_for_all_acked(std::forward<Args>(args)...);
  }

private:
  void log_publisher_not_enabled()
  {
    if (!should_log_) return;
    RCLCPP_WARN(logger_, "Trying to publish message on the topic '%s', but the publisher is not activated",
                this->get_topic_name());
    should_log_ = false;
  }

  std::shared_ptr<PublisherT> publisher_;
  std::string topic_name_;
  bool should_log_ = true;
  rclcpp::Logger logger_;
};
} // namespace rclcpp_lifecycle

#endif // RCLCPP_LIFECYCLE__LIFECYCLE_PUBLISHER_HPP_
