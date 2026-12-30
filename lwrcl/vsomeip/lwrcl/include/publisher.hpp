#ifndef LWRCL_PUBLISHER_HPP_
#define LWRCL_PUBLISHER_HPP_

#include "core/publisher_types.hpp"
#include <atomic>
#include <chrono>
#include <limits>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <vsomeip/vsomeip.hpp>
#include "qos.hpp"
#include "serialized_message.hpp"
#include "vsomeip_header.hpp"

namespace lwrcl
{
  template <typename T>
  class Serialization;

  namespace someip_detail
  {
    // Hand ownership of the encoded bytes to vsomeip. The pointer/length
    // overload would allocate another buffer and copy the entire CDR frame.
    template <typename T>
    auto make_payload(const T &message)
    {
      auto bytes = Serialization<T>::serialize_to_vector(message);
      if (bytes.size() > (std::numeric_limits<vsomeip::length_t>::max)())
        throw std::length_error("SOME/IP payload exceeds length limit");
      auto payload = vsomeip::runtime::get()->create_payload();
      payload->set_data(std::move(bytes));
      return payload;
    }
  }

  template <typename T>
  class LoanedMessage;

  template <typename T>
  class Publisher : public IPublisher, public std::enable_shared_from_this<Publisher<T>>
  {
  public:
    Publisher(
        std::shared_ptr<vsomeip::application> app,
        const std::string &topic_name,
        const QoS &qos)
        : IPublisher(),
          std::enable_shared_from_this<Publisher<T>>(),
          app_(std::move(app)),
          topic_name_(topic_name),
          service_id_(someip_id::topic_to_service_id(topic_name)),
          instance_id_(someip_id::default_instance_id()),
          event_id_(someip_id::default_event_id()),
          eventgroup_id_(someip_id::default_eventgroup_id()),
          state_(std::make_shared<CallbackState>())
    {
      if (!app_)
      {
        throw std::invalid_argument("vsomeip application pointer must not be null");
      }
      try
      {
        auto st = state_;
        app_->register_subscription_handler(
            service_id_, instance_id_, eventgroup_id_,
            [st](vsomeip::client_t, const vsomeip_sec_client_t *,
                 const std::string &, bool subscribed) -> bool {
              std::lock_guard<std::mutex> guard(st->cb_mutex);
              if (!st->alive.load(std::memory_order_acquire))
              {
                return false;
              }
              if (subscribed)
              {
                st->subscriber_count.fetch_add(1, std::memory_order_relaxed);
              }
              else
              {
                int32_t prev = st->subscriber_count.load(std::memory_order_relaxed);
                while (prev > 0 &&
                       !st->subscriber_count.compare_exchange_weak(prev, prev - 1, std::memory_order_relaxed))
                {
                }
              }
              return true;
            });

        // vsomeip 3.8 requires events to be offered before their service;
        // offering the service first leaves late-registered events undelivered.
        std::set<vsomeip::eventgroup_t> eventgroups;
        eventgroups.insert(eventgroup_id_);
        app_->offer_event(
            service_id_, instance_id_, event_id_, eventgroups,
            // A field replays the latest sample to late joiners (e.g. /tf_static).
            qos.get_durability() == QoS::DurabilityPolicy::TRANSIENT_LOCAL
                ? vsomeip::event_type_e::ET_FIELD : vsomeip::event_type_e::ET_EVENT,
            std::chrono::milliseconds::zero(),
            false,  // change_resets_cycle
            // update_on_change must be true: vsomeip 3.8 sends nothing on
            // notify() when it is false (only cyclic updates would go out).
            // Identical payloads are still delivered every time, because the
            // unchanged-value filter only applies to fields, not ET_EVENT.
            true,
            nullptr);

        app_->offer_service(service_id_, instance_id_);
      }
      catch (const std::exception &e)
      {
        cleanup();
        throw std::runtime_error("Failed to create vsomeip publisher: " + std::string(e.what()));
      }
    }

    ~Publisher() override
    {
      cleanup();
    }

    Publisher(const Publisher &) = delete;
    Publisher &operator=(const Publisher &) = delete;
    Publisher(Publisher &&) = delete;
    Publisher &operator=(Publisher &&) = delete;

    void publish(const std::shared_ptr<T> &message) const
    {
      if (!state_->alive.load(std::memory_order_acquire) || !app_ || !message) return;
      publish_impl(*message);
    }

    void publish(std::unique_ptr<T> message) const
    {
      if (!state_->alive.load(std::memory_order_acquire) || !app_ || !message) return;
      publish_impl(*message);
    }

    void publish(T &message) const
    {
      publish_impl(message);
    }

    void publish(const T &message) const
    {
      publish_impl(message);
    }

    void publish(LoanedMessage<T> &&loaned_message);

    int32_t get_subscriber_count() const override
    {
      return state_->subscriber_count.load(std::memory_order_relaxed);
    }

    int32_t get_subscription_count() const
    {
      return get_subscriber_count();
    }

    std::string get_topic_name() const { return topic_name_; }

    bool can_loan_messages() const { return false; }

    LoanedMessage<T> borrow_loaned_message();

    using SharedPtr = std::shared_ptr<Publisher<T>>;

  private:
    struct CallbackState
    {
      std::mutex cb_mutex;
      std::atomic<bool> alive{true};
      std::atomic<int32_t> subscriber_count{0};
    };

    void publish_impl(const T &message) const
    {
      if (!state_->alive.load(std::memory_order_acquire) || !app_) return;

      auto payload = someip_detail::make_payload(message);
      app_->notify(service_id_, instance_id_, event_id_, payload);
    }

    void cleanup()
    {
      {
        std::lock_guard<std::mutex> guard(state_->cb_mutex);
        if (!state_->alive.exchange(false, std::memory_order_acq_rel))
        {
          return;
        }
      }
      if (app_)
      {
        app_->unregister_subscription_handler(service_id_, instance_id_, eventgroup_id_);
        app_->stop_offer_event(service_id_, instance_id_, event_id_);
        app_->stop_offer_service(service_id_, instance_id_);
      }
    }

    std::shared_ptr<vsomeip::application> app_;
    std::string topic_name_;
    vsomeip::service_t service_id_;
    vsomeip::instance_t instance_id_;
    vsomeip::event_t event_id_;
    vsomeip::eventgroup_t eventgroup_id_;
    std::shared_ptr<CallbackState> state_;
  };

  template <typename T>
  class LoanedMessage
  {
  public:
    using MessageType = T;

    explicit LoanedMessage(Publisher<T> &publisher)
        : publisher_(&publisher),
          message_(std::make_unique<T>()),
          is_valid_(message_ != nullptr)
    {
    }

    LoanedMessage(LoanedMessage &&other) noexcept
        : publisher_(other.publisher_),
          message_(std::move(other.message_)),
          is_valid_(other.is_valid_)
    {
      other.publisher_ = nullptr;
      other.is_valid_ = false;
    }

    LoanedMessage &operator=(LoanedMessage &&other) noexcept
    {
      if (this != &other)
      {
        publisher_ = other.publisher_;
        message_ = std::move(other.message_);
        is_valid_ = other.is_valid_;
        other.publisher_ = nullptr;
        other.is_valid_ = false;
      }
      return *this;
    }

    LoanedMessage(const LoanedMessage &) = delete;
    LoanedMessage &operator=(const LoanedMessage &) = delete;

    bool is_valid() const { return is_valid_ && message_ != nullptr; }
    bool is_loaned() const { return false; }

    T &get()
    {
      if (!is_valid()) throw std::runtime_error("Attempting to access invalid loaned message");
      return *message_;
    }

    const T &get() const
    {
      if (!is_valid()) throw std::runtime_error("Attempting to access invalid loaned message");
      return *message_;
    }

    T *operator->() { return &get(); }
    const T *operator->() const { return &get(); }
    T &operator*() { return get(); }
    const T &operator*() const { return get(); }

    std::unique_ptr<T> release_heap_sample()
    {
      is_valid_ = false;
      return std::move(message_);
    }

  private:
    Publisher<T> *publisher_;
    std::unique_ptr<T> message_;
    bool is_valid_;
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

    auto sample = loaned_message.release_heap_sample();
    if (!sample)
    {
      throw std::runtime_error("Failed to publish loaned message: heap sample is invalid");
    }
    publish_impl(*sample);
  }
} // namespace lwrcl

#endif // LWRCL_PUBLISHER_HPP_
