#ifndef LWRCL_PUBLISHER_HPP_
#define LWRCL_PUBLISHER_HPP_

#include <atomic>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <dds/dds.hpp>
#include "qos.hpp"

namespace lwrcl
{
  template <typename T>
  class LoanedMessage;

  template <typename T>
  class PublisherListener : public dds::pub::NoOpDataWriterListener<T>
  {
  public:
    void on_publication_matched(
        dds::pub::DataWriter<T> & /*writer*/,
        const dds::core::status::PublicationMatchedStatus &status) override
    {
      count.store(status.current_count(), std::memory_order_relaxed);
    }

    std::atomic<int32_t> count{0};
  };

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
    Publisher(
        std::shared_ptr<dds::domain::DomainParticipant> participant_owner,
        const std::string &topic_name,
        const QoS &qos)
        : Publisher(participant_owner.get(), topic_name, qos, participant_owner)
    {
    }

    Publisher(dds::domain::DomainParticipant *participant, const std::string &topic_name, const QoS &qos)
        : Publisher(participant, topic_name, qos, nullptr)
    {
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
      if (writer_ && message)
      {
        writer_->write(*message);
      }
    }

    void publish(std::unique_ptr<T> message) const
    {
      if (writer_ && message)
      {
        writer_->write(*message);
      }
    }

    void publish(T &message) const
    {
      if (writer_)
      {
        writer_->write(message);
      }
    }

    void publish(const T &message) const
    {
      if (writer_)
      {
        writer_->write(message);
      }
    }

    void publish(LoanedMessage<T> &&loaned_message);

    int32_t get_subscriber_count() const override
    {
      return listener_.count.load(std::memory_order_relaxed);
    }

    int32_t get_subscription_count() const
    {
      return get_subscriber_count();
    }

    std::string get_topic_name() const
    {
      if (topic_)
      {
        return topic_->name();
      }
      return "";
    }

    LoanedMessage<T> borrow_loaned_message();

    bool can_loan_messages() const
    {
      return writer_ != nullptr;
    }

    bool is_native_loan_supported() const
    {
      if (!writer_)
      {
        return false;
      }
      try
      {
        return writer_->delegate()->is_loan_supported();
      }
      catch (...)
      {
        return false;
      }
    }

    dds::pub::DataWriter<T> *get_writer() const { return writer_.get(); }
    std::shared_ptr<dds::pub::DataWriter<T>> get_writer_shared() const { return writer_; }

    using SharedPtr = std::shared_ptr<Publisher<T>>;

  private:
    Publisher(
        dds::domain::DomainParticipant *participant,
        const std::string &topic_name,
        const QoS &qos,
        std::shared_ptr<dds::domain::DomainParticipant> participant_owner)
        : IPublisher(),
          std::enable_shared_from_this<Publisher<T>>(),
          participant_owner_(std::move(participant_owner)),
          participant_(participant),
          topic_(nullptr),
          publisher_(nullptr),
          writer_(nullptr),
          topic_owned_(false)
    {
      if (participant_ == nullptr)
      {
        throw std::invalid_argument("DomainParticipant pointer must not be null");
      }

      try
      {
        publisher_ = std::make_shared<dds::pub::Publisher>(*participant_);
        dds::topic::qos::TopicQos topic_qos;
        topic_ = std::make_shared<dds::topic::Topic<T>>(*participant_, topic_name, topic_qos);
        topic_owned_ = true;

        dds::pub::qos::DataWriterQos writer_qos;

        if (qos.get_history() == QoS::HistoryPolicy::KEEP_ALL)
        {
          writer_qos << dds::core::policy::History::KeepAll();
        }
        else
        {
          writer_qos << dds::core::policy::History::KeepLast(static_cast<int32_t>(qos.get_depth()));
        }

        if (qos.get_reliability() == QoS::ReliabilityPolicy::BEST_EFFORT)
        {
          writer_qos << dds::core::policy::Reliability::BestEffort();
        }
        else
        {
          writer_qos << dds::core::policy::Reliability::Reliable();
        }

        if (qos.get_durability() == QoS::DurabilityPolicy::VOLATILE)
        {
          writer_qos << dds::core::policy::Durability::Volatile();
        }
        else
        {
          writer_qos << dds::core::policy::Durability::TransientLocal();
          // The iceoryx PSMX does not keep history for late-joining readers,
          // so transient-local data (e.g. /tf_static) goes over the network.
          writer_qos << dds::core::policy::PSMXInstances(dds::core::StringSeq{});
        }

        const auto deadline = qos.get_deadline();
        if (!deadline.is_infinite())
        {
          writer_qos << dds::core::policy::Deadline(
              dds::core::Duration(static_cast<int32_t>(deadline.sec), deadline.nsec));
        }

        const auto lifespan = qos.get_lifespan();
        if (!lifespan.is_infinite())
        {
          writer_qos << dds::core::policy::Lifespan(
              dds::core::Duration(static_cast<int32_t>(lifespan.sec), lifespan.nsec));
        }

        const auto lease = qos.get_liveliness_lease_duration();
        const dds::core::Duration lease_dur =
            lease.is_infinite()
                ? dds::core::Duration::infinite()
                : dds::core::Duration(static_cast<int32_t>(lease.sec), lease.nsec);
        if (qos.get_liveliness() == QoS::LivelinessPolicy::MANUAL_BY_TOPIC)
        {
          writer_qos << dds::core::policy::Liveliness::ManualByTopic(lease_dur);
        }
        else
        {
          writer_qos << dds::core::policy::Liveliness::Automatic(lease_dur);
        }

        writer_ = std::make_shared<dds::pub::DataWriter<T>>(
            *publisher_, *topic_, writer_qos, &listener_,
            dds::core::status::StatusMask::publication_matched());
      }
      catch (const dds::core::Exception &e)
      {
        cleanup();
        throw std::runtime_error("Failed to create publisher: " + std::string(e.what()));
      }
    }

    void cleanup()
    {
      if (writer_)
      {
        try
        {
          writer_->listener(nullptr, dds::core::status::StatusMask::none());
        }
        catch (...)
        {
        }
        writer_.reset();
      }
      if (publisher_)
      {
        publisher_.reset();
      }
      if (topic_ && topic_owned_)
      {
        topic_.reset();
      }
    }

    std::shared_ptr<dds::domain::DomainParticipant> participant_owner_;
    dds::domain::DomainParticipant *participant_;
    std::shared_ptr<dds::topic::Topic<T>> topic_;
    std::shared_ptr<dds::pub::Publisher> publisher_;
    PublisherListener<T> listener_; // declared before writer_ so listener outlives writer_
    std::shared_ptr<dds::pub::DataWriter<T>> writer_;
    bool topic_owned_;
  };

  template <typename T>
  class LoanedMessage
  {
  public:
    using MessageType = T;

    explicit LoanedMessage(Publisher<T> &publisher)
        : publisher_(&publisher),
          writer_(publisher.get_writer_shared()),
          message_(nullptr),
          is_valid_(false),
          loaned_(false)
    {
      if (publisher_ != nullptr && writer_ != nullptr &&
          publisher_->is_native_loan_supported())
      {
        try
        {
          message_ = &writer_->delegate()->loan_sample();
          is_valid_ = true;
          loaned_ = true;
          return;
        }
        catch (...)
        {
        }
      }

      message_ = new T();
      is_valid_ = true;
      loaned_ = false;
    }

    LoanedMessage(LoanedMessage &&other) noexcept
        : publisher_(other.publisher_),
          writer_(std::move(other.writer_)),
          message_(other.message_),
          is_valid_(other.is_valid_),
          loaned_(other.loaned_)
    {
      other.publisher_ = nullptr;
      other.message_ = nullptr;
      other.is_valid_ = false;
      other.loaned_ = false;
    }

    LoanedMessage &operator=(LoanedMessage &&other) noexcept
    {
      if (this != &other)
      {
        release();
        publisher_ = other.publisher_;
        writer_ = std::move(other.writer_);
        message_ = other.message_;
        is_valid_ = other.is_valid_;
        loaned_ = other.loaned_;
        other.publisher_ = nullptr;
        other.message_ = nullptr;
        other.is_valid_ = false;
        other.loaned_ = false;
      }
      return *this;
    }

    ~LoanedMessage()
    {
      release();
    }

    LoanedMessage(const LoanedMessage &) = delete;
    LoanedMessage &operator=(const LoanedMessage &) = delete;

    bool is_valid() const { return is_valid_ && message_ != nullptr; }

    T &get()
    {
      if (!is_valid_ || message_ == nullptr)
        throw std::runtime_error("Attempting to access invalid loaned message");
      return *message_;
    }
    const T &get() const
    {
      if (!is_valid_ || message_ == nullptr)
        throw std::runtime_error("Attempting to access invalid loaned message");
      return *message_;
    }

    T *operator->() { return &get(); }
    const T *operator->() const { return &get(); }

    T &operator*() { return get(); }
    const T &operator*() const { return get(); }

    T *release_ownership()
    {
      T *msg = message_;
      message_ = nullptr;
      is_valid_ = false;
      return msg;
    }

    bool is_loaned() const { return loaned_; }
    Publisher<T> *get_publisher() const { return publisher_; }

  private:
    void release()
    {
      if (message_ != nullptr)
      {
        if (!loaned_)
        {
          delete message_;
        }
        else if (writer_ != nullptr)
        {
          try
          {
            writer_->delegate()->return_loan(*message_);
          }
          catch (...)
          {
          }
        }
        message_ = nullptr;
      }
      is_valid_ = false;
      loaned_ = false;
    }

    Publisher<T> *publisher_;
    std::shared_ptr<dds::pub::DataWriter<T>> writer_;
    T *message_;
    bool is_valid_;
    bool loaned_;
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

    if (writer_ == nullptr)
    {
      throw std::runtime_error("Failed to publish loaned message: DataWriter is null");
    }

    if (loaned_message.is_loaned() && loaned_message.get_publisher() != this)
    {
      throw std::runtime_error("Cannot publish a loaned message borrowed from a different publisher");
    }

    const bool native_loan = loaned_message.is_loaned();
    T *msg = loaned_message.release_ownership();
    if (msg != nullptr)
    {
      try
      {
        writer_->write(*msg);
      }
      catch (...)
      {
        if (native_loan)
        {
          try
          {
            writer_->delegate()->return_loan(*msg);
          }
          catch (...)
          {
          }
        }
        else
        {
          delete msg;
        }
        throw;
      }
    }

    if (!native_loan)
    {
      delete msg;
    }
  }
} // namespace lwrcl

#endif // LWRCL_PUBLISHER_HPP_
