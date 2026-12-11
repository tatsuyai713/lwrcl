#ifndef LWRCL_PUBLISHER_HPP_
#define LWRCL_PUBLISHER_HPP_

#include <atomic>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "fast_dds_header.hpp"
#include "qos.hpp"

namespace lwrcl
{

  template <typename T>
  class LoanedMessage;

  class PublisherListener : public dds::DataWriterListener
  {
  public:
    void on_publication_matched(dds::DataWriter *, const dds::PublicationMatchedStatus &status) override
    {
      count.store(status.current_count, std::memory_order_relaxed);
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
        std::shared_ptr<dds::DomainParticipant> participant_owner,
        const std::string &topic_name,
        const QoS &qos)
        : Publisher(participant_owner.get(), topic_name, qos, participant_owner)
    {
    }

    Publisher(dds::DomainParticipant *participant, const std::string &topic_name, const QoS &qos)
        : Publisher(participant, topic_name, qos, nullptr)
    {
    }

    ~Publisher() override
    {
      if (writer_ != nullptr)
      {
        writer_->set_listener(nullptr, dds::StatusMask::none());
        if (publisher_ != nullptr)
        {
          publisher_->delete_datawriter(writer_);
        }
        writer_ = nullptr;
      }
      if (publisher_ != nullptr && participant_ != nullptr)
      {
        participant_->delete_publisher(publisher_);
        publisher_ = nullptr;
      }
      if (topic_ != nullptr && participant_ != nullptr)
      {
        // Attempt topic cleanup; returns RETCODE_PRECONDITION_NOT_MET harmlessly if still referenced.
        (void)participant_->delete_topic(topic_);
        topic_ = nullptr;
      }
    }

    Publisher(const Publisher &) = delete;
    Publisher &operator=(const Publisher &) = delete;
    Publisher(Publisher &&) = delete;
    Publisher &operator=(Publisher &&) = delete;

    void publish(const std::shared_ptr<T> &message) const
    {
      if (!message || writer_ == nullptr)
      {
        return;
      }
      writer_->write(message.get());
    }

    void publish(std::unique_ptr<T> message) const
    {
      if (!message || writer_ == nullptr)
      {
        return;
      }
      writer_->write(message.get());
    }

    void publish(T &message) const
    {
      if (writer_ == nullptr)
      {
        return;
      }
      writer_->write(&message);
    }

    void publish(const T &message) const
    {
      if (writer_ == nullptr)
      {
        return;
      }
      writer_->write(const_cast<T *>(&message));
    }

    // Publish a loaned message (zero-copy publish)
    void publish(LoanedMessage<T> &&loaned_message);

    int32_t get_subscriber_count() const override
    {
      return listener_.count.load(std::memory_order_relaxed);
    }

    // Alias for rclcpp compatibility
    int32_t get_subscription_count() const
    {
      return get_subscriber_count();
    }

    // Get the topic name
    std::string get_topic_name() const
    {
      if (topic_)
      {
        return topic_->get_name();
      }
      return "";
    }

    // Zero-copy API: borrow a loaned message
    LoanedMessage<T> borrow_loaned_message();

    // Check if the publisher can loan messages (true only for plain fixed-size types)
    bool can_loan_messages() const
    {
      if (writer_ == nullptr)
      {
        return false;
      }
      auto ts = message_type_.get_type_support();
      if (!ts)
      {
        return false;
      }
      return ts->is_plain(eprosima::fastdds::dds::DEFAULT_DATA_REPRESENTATION);
    }

    dds::DataWriter *get_writer() const { return writer_; }

    using SharedPtr = std::shared_ptr<Publisher<T>>;

  private:
    Publisher(
        dds::DomainParticipant *participant,
        const std::string &topic_name,
        const QoS &qos,
        std::shared_ptr<dds::DomainParticipant> participant_owner)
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

      lwrcl::dds::TopicQos topic_qos = lwrcl::dds::TOPIC_QOS_DEFAULT();

      using ParentType = typename ParentTypeTraits<T>::Type;
      message_type_ = lwrcl::MessageType(new ParentType());

      if (message_type_.get_type_support().register_type(participant_) != dds::RETCODE_OK)
      {
        throw std::runtime_error("Failed to register message type");
      }

      std::string type_name = message_type_.get_type_support().get_type_name();

      publisher_ = participant_->create_publisher(dds::PUBLISHER_QOS_DEFAULT());
      if (!publisher_)
      {
        throw std::runtime_error("Failed to create publisher");
      }
      dds::Topic *retrieved_topic =
          dynamic_cast<eprosima::fastdds::dds::Topic *>(participant_->lookup_topicdescription(topic_name));
      if (retrieved_topic == nullptr)
      {
        topic_ = participant_->create_topic(topic_name, type_name, topic_qos);
        if (!topic_)
        {
          participant_->delete_publisher(publisher_);
          publisher_ = nullptr;
          throw std::runtime_error("Failed to create topic");
        }
        topic_owned_ = true;
      }
      else
      {
        if (retrieved_topic->get_type_name() != type_name)
        {
          participant_->delete_publisher(publisher_);
          publisher_ = nullptr;
          throw std::runtime_error("Topic '" + topic_name + "' already exists with incompatible type '" +
                                   retrieved_topic->get_type_name() + "' (expected '" + type_name + "')");
        }
        topic_ = retrieved_topic;
        topic_owned_ = false;
      }

      dds::DataWriterQos writer_qos = publisher_->get_default_datawriter_qos();
      writer_qos.endpoint().history_memory_policy = rtps::PREALLOCATED_WITH_REALLOC_MEMORY_MODE;

      writer_qos.history().depth = static_cast<int32_t>(qos.get_depth());
      if (qos.get_history() == QoS::HistoryPolicy::KEEP_ALL)
      {
        writer_qos.history().kind = eprosima::fastdds::dds::KEEP_ALL_HISTORY_QOS;
      }
      else
      {
        writer_qos.history().kind = eprosima::fastdds::dds::KEEP_LAST_HISTORY_QOS;
      }
      if (qos.get_reliability() == QoS::ReliabilityPolicy::BEST_EFFORT)
      {
        writer_qos.reliability().kind = eprosima::fastdds::dds::BEST_EFFORT_RELIABILITY_QOS;
      }
      else
      {
        writer_qos.reliability().kind = eprosima::fastdds::dds::RELIABLE_RELIABILITY_QOS;
      }
      if (qos.get_durability() == QoS::DurabilityPolicy::VOLATILE)
      {
        writer_qos.durability().kind = eprosima::fastdds::dds::VOLATILE_DURABILITY_QOS;
      }
      else
      {
        writer_qos.durability().kind = eprosima::fastdds::dds::TRANSIENT_LOCAL_DURABILITY_QOS;
      }

      if (qos.get_liveliness() == QoS::LivelinessPolicy::AUTOMATIC)
      {
        writer_qos.liveliness().kind = eprosima::fastdds::dds::AUTOMATIC_LIVELINESS_QOS;
      }
      else
      {
        writer_qos.liveliness().kind = eprosima::fastdds::dds::MANUAL_BY_TOPIC_LIVELINESS_QOS;
      }

      auto liveliness_lease = qos.get_liveliness_lease_duration();
      if (!liveliness_lease.is_infinite())
      {
        writer_qos.liveliness().lease_duration.seconds = static_cast<int32_t>(liveliness_lease.sec);
        writer_qos.liveliness().lease_duration.nanosec = liveliness_lease.nsec;
      }

      auto deadline = qos.get_deadline();
      if (!deadline.is_infinite())
      {
        writer_qos.deadline().period.seconds = static_cast<int32_t>(deadline.sec);
        writer_qos.deadline().period.nanosec = deadline.nsec;
      }

      auto lifespan = qos.get_lifespan();
      if (!lifespan.is_infinite())
      {
        writer_qos.lifespan().duration.seconds = static_cast<int32_t>(lifespan.sec);
        writer_qos.lifespan().duration.nanosec = lifespan.nsec;
      }

      writer_qos.publish_mode().kind = eprosima::fastdds::dds::SYNCHRONOUS_PUBLISH_MODE;
      writer_qos.data_sharing().automatic();
      writer_ = publisher_->create_datawriter(
          topic_, writer_qos, &listener_, eprosima::fastdds::dds::StatusMask::all());
      if (!writer_)
      {
        participant_->delete_publisher(publisher_);
        publisher_ = nullptr;
        if (topic_owned_)
        {
          (void)participant_->delete_topic(topic_);
        }
        topic_ = nullptr;
        throw std::runtime_error("Failed to create datawriter");
      }
    }

    std::shared_ptr<dds::DomainParticipant> participant_owner_;
    dds::DomainParticipant *participant_;
    MessageType message_type_;
    dds::Topic *topic_;
    dds::Publisher *publisher_;
    PublisherListener listener_; // declared before writer_ so listener outlives writer_
    dds::DataWriter *writer_;
    bool topic_owned_;
  };

  // LoanedMessage class for zero-copy publishing
  template <typename T>
  class LoanedMessage
  {
  public:
    using MessageType = T;

    explicit LoanedMessage(Publisher<T> &publisher)
        : publisher_(&publisher),
          publisher_weak_(publisher.weak_from_this()),
          message_(nullptr),
          is_valid_(false),
          loaned_(false)
    {
      void *sample = nullptr;
      auto *writer = publisher_->get_writer();
      if (writer != nullptr && writer->loan_sample(sample) == dds::RETCODE_OK && sample != nullptr)
      {
        message_ = static_cast<T *>(sample);
        is_valid_ = true;
        loaned_ = true;
      }
      else
      {
        message_ = new T();
        is_valid_ = true;
        loaned_ = false;
      }
    }

    LoanedMessage(LoanedMessage &&other) noexcept
        : publisher_(other.publisher_),
          publisher_weak_(std::move(other.publisher_weak_)),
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
        publisher_weak_ = std::move(other.publisher_weak_);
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
        if (loaned_)
        {
          if (auto pub = publisher_weak_.lock())
          {
            void *sample = message_;
            auto *writer = pub->get_writer();
            if (writer != nullptr)
            {
              writer->discard_loan(sample);
            }
          }
        }
        else
        {
          delete message_;
        }
        message_ = nullptr;
      }
      is_valid_ = false;
    }

    Publisher<T> *publisher_;
    std::weak_ptr<Publisher<T>> publisher_weak_;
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

    if (loaned_message.is_loaned())
    {
      if (loaned_message.get_publisher() != this)
      {
        throw std::runtime_error("Cannot publish loaned message borrowed from a different publisher");
      }

      T *msg = loaned_message.release_ownership();
      dds::ReturnCode_t ret = dds::RETCODE_ERROR;
      try
      {
        ret = writer_->write(msg);
      }
      catch (...)
      {
        void *sample = msg;
        writer_->discard_loan(sample);
        throw;
      }
      if (ret != dds::RETCODE_OK)
      {
        void *sample = msg;
        writer_->discard_loan(sample);
        throw std::runtime_error("Failed to publish loaned message");
      }
    }
    else
    {
      T *msg = loaned_message.release_ownership();
      dds::ReturnCode_t ret = dds::RETCODE_ERROR;
      try
      {
        ret = writer_->write(msg);
      }
      catch (...)
      {
        delete msg;
        throw;
      }
      delete msg;
      if (ret != dds::RETCODE_OK)
      {
        throw std::runtime_error("Failed to publish loaned message");
      }
    }
  }
} // namespace lwrcl

#endif // LWRCL_PUBLISHER_HPP_
