#ifndef LWRCL_PUBLISHER_HPP_
#define LWRCL_PUBLISHER_HPP_

#include <atomic>
#include <cstdint>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>

#include "adaptive_autosar_header.hpp"
#include <lwrcl_autosar_proxy_skeleton.hpp>
#include "qos.hpp"

namespace lwrcl
{
  template <typename T>
  class LoanedMessage;

  class IPublisher
  {
  public:
    virtual ~IPublisher() = default;

    IPublisher(const IPublisher &) = delete;
    IPublisher &operator=(const IPublisher &) = delete;
    IPublisher(IPublisher &&) = default;
    IPublisher &operator=(IPublisher &&) = default;
    virtual int32_t get_subscriber_count() const = 0;

  protected:
    IPublisher() = default;
  };

  template <typename T>
  class Publisher : public IPublisher, public std::enable_shared_from_this<Publisher<T>>
  {
  public:
    Publisher(AutosarDomainParticipant *participant, const std::string &topic_name, const QoS &qos)
        : IPublisher(),
          std::enable_shared_from_this<Publisher<T>>(),
          topic_name_(topic_name),
          subscriber_count_(0)
    {
      (void)participant;
      (void)qos; // QoS is configured by Adaptive AUTOSAR deployment manifest

      try
      {
        skeleton_ = std::make_unique<autosar_generated::TopicEventSkeleton<T>>(topic_name_);

        auto offer_service_result = skeleton_->OfferService();
        if (!offer_service_result.HasValue())
        {
          skeleton_.reset();
          throw std::runtime_error("Failed to offer AUTOSAR event service.");
        }
        auto offer_event_result = skeleton_->Event.Offer();
        if (!offer_event_result.HasValue())
        {
          skeleton_->StopOfferService();
          skeleton_.reset();
          throw std::runtime_error("Failed to offer AUTOSAR event.");
        }
        subscriber_count_.store(1);
      }
      catch (const std::exception &e)
      {
        if (skeleton_)
        {
          try
          {
            skeleton_->Event.StopOffer();
            skeleton_->StopOfferService();
          }
          catch (...)
          {
          }
          skeleton_.reset();
        }
        throw std::runtime_error("Failed to create publisher: " + std::string(e.what()));
      }
    }

    ~Publisher()
    {
      if (skeleton_)
      {
        try
        {
          skeleton_->Event.StopOffer();
          skeleton_->StopOfferService();
        }
        catch (...)
        {
        }
      }
    }

    Publisher(const Publisher &) = delete;
    Publisher &operator=(const Publisher &) = delete;
    Publisher(Publisher &&) = delete;
    Publisher &operator=(Publisher &&) = delete;

    void publish(const std::shared_ptr<T> &message) const
    {
      if (message)
      {
        publish_impl(*message);
      }
    }

    void publish(std::unique_ptr<T> message) const
    {
      if (message)
      {
        publish_impl(*message);
      }
    }

    void publish(T &message) const
    {
      publish_impl(message);
    }

    void publish(const T &message) const
    {
      publish_impl(message);
    }

    // Publish a loaned message (zero-copy when supported by runtime binding)
    void publish(LoanedMessage<T> &&loaned_message);

    int32_t get_subscriber_count() const override
    {
      return subscriber_count_.load();
    }

    // Alias for rclcpp compatibility
    int32_t get_subscription_count() const
    {
      return get_subscriber_count();
    }

    std::string get_topic_name() const
    {
      return topic_name_;
    }

    // Loaned API is always available; runtime binding decides copy/zero-copy path.
    LoanedMessage<T> borrow_loaned_message();

    bool can_loan_messages() const
    {
      return true;
    }

    using SharedPtr = std::shared_ptr<Publisher<T>>;

  private:
    friend class LoanedMessage<T>;

    bool try_allocate_loaned_sample(ara::com::SampleAllocateePtr<T> &out_sample) const
    {
      if (!skeleton_)
      {
        return false;
      }

      auto alloc_result = skeleton_->Event.Allocate();
      if (!alloc_result.HasValue())
      {
        return false;
      }

      out_sample = std::move(alloc_result).Value();
      return static_cast<bool>(out_sample);
    }

    void publish_impl(const T &message) const
    {
      if (!skeleton_)
      {
        return;
      }
      if constexpr (std::is_void_v<decltype(skeleton_->Event.Send(message))>)
      {
        skeleton_->Event.Send(message);
      }
      else
      {
        auto send_result = skeleton_->Event.Send(message);
        if (!send_result.HasValue())
        {
          std::cerr << "[WARN] AUTOSAR Event.Send() failed on topic: " << topic_name_ << std::endl;
        }
      }
    }

    std::string topic_name_;
    std::unique_ptr<autosar_generated::TopicEventSkeleton<T>> skeleton_;
    mutable std::atomic<int32_t> subscriber_count_;
  };

  template <typename T>
  class LoanedMessage
  {
  public:
    using MessageType = T;

    explicit LoanedMessage(Publisher<T> &publisher)
        : publisher_ref_(),
          message_(nullptr),
          is_valid_(false),
          backend_allocated_(false)
    {
      try
      {
        publisher_ref_ = publisher.weak_from_this();
      }
      catch (...)
      {
      }

      if (publisher.try_allocate_loaned_sample(loaned_sample_))
      {
        message_ = loaned_sample_.Get();
        is_valid_ = message_ != nullptr;
        backend_allocated_ = is_valid_;
        if (is_valid_)
        {
          return;
        }
      }

      heap_message_ = std::make_unique<T>();
      message_ = heap_message_.get();
      is_valid_ = message_ != nullptr;
      backend_allocated_ = false;
    }

    LoanedMessage(LoanedMessage &&other) noexcept
        : publisher_ref_(std::move(other.publisher_ref_)),
          loaned_sample_(std::move(other.loaned_sample_)),
          heap_message_(std::move(other.heap_message_)),
          message_(other.message_),
          is_valid_(other.is_valid_),
          backend_allocated_(other.backend_allocated_)
    {
      other.message_ = nullptr;
      other.is_valid_ = false;
      other.backend_allocated_ = false;
    }

    LoanedMessage &operator=(LoanedMessage &&other) noexcept
    {
      if (this != &other)
      {
        publisher_ref_ = std::move(other.publisher_ref_);
        loaned_sample_ = std::move(other.loaned_sample_);
        heap_message_ = std::move(other.heap_message_);
        message_ = other.message_;
        is_valid_ = other.is_valid_;
        backend_allocated_ = other.backend_allocated_;

        other.message_ = nullptr;
        other.is_valid_ = false;
        other.backend_allocated_ = false;
      }
      return *this;
    }

    ~LoanedMessage() = default;

    LoanedMessage(const LoanedMessage &) = delete;
    LoanedMessage &operator=(const LoanedMessage &) = delete;

    bool is_valid() const
    {
      return is_valid_ && message_ != nullptr;
    }

    // true when allocated via ara::com::SkeletonEvent::Allocate().
    bool is_loaned() const
    {
      return backend_allocated_;
    }

    T &get()
    {
      if (!is_valid_ || message_ == nullptr)
      {
        throw std::runtime_error("Attempting to access invalid loaned message");
      }
      return *message_;
    }

    const T &get() const
    {
      if (!is_valid_ || message_ == nullptr)
      {
        throw std::runtime_error("Attempting to access invalid loaned message");
      }
      return *message_;
    }

    T *operator->()
    {
      return &get();
    }

    const T *operator->() const
    {
      return &get();
    }

    T &operator*()
    {
      return get();
    }

    const T &operator*() const
    {
      return get();
    }

    T *release_heap_sample()
    {
      if (backend_allocated_)
      {
        return nullptr;
      }

      is_valid_ = false;
      message_ = nullptr;
      return heap_message_.release();
    }

    ara::com::SampleAllocateePtr<T> release_loaned_sample()
    {
      if (!backend_allocated_)
      {
        return ara::com::SampleAllocateePtr<T>();
      }

      is_valid_ = false;
      message_ = nullptr;
      backend_allocated_ = false;
      return std::move(loaned_sample_);
    }

  private:
    std::weak_ptr<Publisher<T>> publisher_ref_;
    ara::com::SampleAllocateePtr<T> loaned_sample_;
    std::unique_ptr<T> heap_message_;
    T *message_;
    bool is_valid_;
    bool backend_allocated_;
  };

  template <typename T>
  LoanedMessage<T> Publisher<T>::borrow_loaned_message()
  {
    return LoanedMessage<T>(*this);
  }

  template <typename T>
  void Publisher<T>::publish(LoanedMessage<T> &&loaned_message)
  {
    if (!loaned_message.is_valid())
    {
      throw std::runtime_error("Cannot publish invalid loaned message");
    }

    if (!skeleton_)
    {
      throw std::runtime_error("Failed to publish loaned message: skeleton is null");
    }

    if (loaned_message.is_loaned())
    {
      // Always release ownership from loaned_message so it cannot be reused after publish().
      auto sample = loaned_message.release_loaned_sample();
      if (!sample)
      {
        throw std::runtime_error("Failed to publish loaned message: allocated sample is invalid");
      }

      // Generated bindings currently route SendAllocated as raw bytes.
      // For non-trivially-copyable ROS messages, use safe typed Send().
      if constexpr (!std::is_trivially_copyable_v<T>)
      {
        if constexpr (std::is_void_v<decltype(skeleton_->Event.Send(*sample))>)
        {
          skeleton_->Event.Send(*sample);
        }
        else
        {
          auto send_result = skeleton_->Event.Send(*sample);
          if (!send_result.HasValue())
          {
            std::cerr << "[WARN] AUTOSAR Event.Send() failed on topic: " << topic_name_ << std::endl;
          }
        }
        return;
      }
      else
      {
        if constexpr (std::is_void_v<decltype(skeleton_->Event.Send(std::move(sample)))>)
        {
          skeleton_->Event.Send(std::move(sample));
        }
        else
        {
          auto send_result = skeleton_->Event.Send(std::move(sample));
          if (!send_result.HasValue())
          {
            std::cerr << "[WARN] AUTOSAR Event.Send(SampleAllocateePtr) failed on topic: "
                      << topic_name_ << std::endl;
          }
        }
        return;
      }
    }

    std::unique_ptr<T> sample_guard(loaned_message.release_heap_sample());
    if (!sample_guard)
    {
      throw std::runtime_error("Failed to publish loaned message: heap sample is invalid");
    }
    if constexpr (std::is_void_v<decltype(skeleton_->Event.Send(*sample_guard))>)
    {
      skeleton_->Event.Send(*sample_guard);
    }
    else
    {
      auto send_result = skeleton_->Event.Send(*sample_guard);
      if (!send_result.HasValue())
      {
        std::cerr << "[WARN] AUTOSAR Event.Send() failed on topic: " << topic_name_ << std::endl;
      }
    }
  }

} // namespace lwrcl

#endif // LWRCL_PUBLISHER_HPP_
