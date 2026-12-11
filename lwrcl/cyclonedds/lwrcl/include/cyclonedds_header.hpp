#ifndef LWRCL_CYCLONEDDS_HEADER_HPP_
#define LWRCL_CYCLONEDDS_HEADER_HPP_

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <typeinfo>
#include <unordered_map>
#include <vector>

#include <dds/dds.hpp>

namespace lwrcl
{
  bool ok(void);

  namespace dds
  {
    using DomainParticipant = ::dds::domain::DomainParticipant;
    using DomainParticipantListener = ::dds::domain::DomainParticipantListener;
    using DomainParticipantQos = ::dds::domain::qos::DomainParticipantQos;

    inline ::dds::domain::qos::DomainParticipantQos PARTICIPANT_QOS_DEFAULT()
    {
      return ::dds::domain::qos::DomainParticipantQos();
    }

    template <typename T>
    using DataReader = ::dds::sub::DataReader<T>;
    template <typename T>
    using DataReaderListener = ::dds::sub::DataReaderListener<T>;
    using DataReaderQos = ::dds::sub::qos::DataReaderQos;

    inline ::dds::sub::qos::DataReaderQos DATAREADER_QOS_DEFAULT()
    {
      return ::dds::sub::qos::DataReaderQos();
    }

    template <typename T>
    using DataWriter = ::dds::pub::DataWriter<T>;
    template <typename T>
    using DataWriterListener = ::dds::pub::DataWriterListener<T>;
    using DataWriterQos = ::dds::pub::qos::DataWriterQos;

    inline ::dds::pub::qos::DataWriterQos DATAWRITER_QOS_DEFAULT()
    {
      return ::dds::pub::qos::DataWriterQos();
    }

    using Publisher = ::dds::pub::Publisher;
    using PublisherQos = ::dds::pub::qos::PublisherQos;

    inline ::dds::pub::qos::PublisherQos PUBLISHER_QOS_DEFAULT()
    {
      return ::dds::pub::qos::PublisherQos();
    }

    using Subscriber = ::dds::sub::Subscriber;
    using SubscriberQos = ::dds::sub::qos::SubscriberQos;

    inline ::dds::sub::qos::SubscriberQos SUBSCRIBER_QOS_DEFAULT()
    {
      return ::dds::sub::qos::SubscriberQos();
    }

    using PublicationMatchedStatus = ::dds::core::status::PublicationMatchedStatus;
    using SubscriptionMatchedStatus = ::dds::core::status::SubscriptionMatchedStatus;
    using SampleInfo = ::dds::sub::SampleInfo;
    using StatusMask = ::dds::core::status::StatusMask;

    template <typename T>
    using Topic = ::dds::topic::Topic<T>;
    using TopicDescription = ::dds::topic::TopicDescription;
    using TopicQos = ::dds::topic::qos::TopicQos;

    inline ::dds::topic::qos::TopicQos TOPIC_QOS_DEFAULT()
    {
      return ::dds::topic::qos::TopicQos();
    }

    using DomainId_t = uint32_t;
    using ReturnCode_t = int32_t;

    using DurabilityQosPolicyKind_t = ::dds::core::policy::Durability::Kind;

    inline DurabilityQosPolicyKind_t VOLATILE_DURABILITY_QOS()
    {
      return ::dds::core::policy::Durability::Kind::VOLATILE;
    }
    inline DurabilityQosPolicyKind_t TRANSIENT_LOCAL_DURABILITY_QOS()
    {
      return ::dds::core::policy::Durability::Kind::TRANSIENT_LOCAL;
    }
    inline DurabilityQosPolicyKind_t TRANSIENT_DURABILITY_QOS()
    {
      return ::dds::core::policy::Durability::Kind::TRANSIENT;
    }
    inline DurabilityQosPolicyKind_t PERSISTENT_DURABILITY_QOS()
    {
      return ::dds::core::policy::Durability::Kind::PERSISTENT;
    }

    using ReliabilityQosPolicyKind = ::dds::core::policy::Reliability::Kind;

    inline ReliabilityQosPolicyKind BEST_EFFORT_RELIABILITY_QOS()
    {
      return ::dds::core::policy::Reliability::Kind::BEST_EFFORT;
    }
    inline ReliabilityQosPolicyKind RELIABLE_RELIABILITY_QOS()
    {
      return ::dds::core::policy::Reliability::Kind::RELIABLE;
    }
  } // namespace dds

  namespace rtps
  {
    enum class MemoryManagementPolicy_t
    {
      PREALLOCATED_WITH_REALLOC_MEMORY_MODE
    };

    enum class DiscoveryProtocol_t
    {
      SIMPLE,
      EXTERNAL
    };

    inline constexpr MemoryManagementPolicy_t PREALLOCATED_WITH_REALLOC_MEMORY_MODE =
        MemoryManagementPolicy_t::PREALLOCATED_WITH_REALLOC_MEMORY_MODE;
  } // namespace rtps

  class MessageType : public std::enable_shared_from_this<MessageType>
  {
  public:
    using SharedPtr = std::shared_ptr<MessageType>;
    MessageType() = default;

    template <typename T>
    explicit MessageType(T * /*message_type*/)
        : type_name_(typeid(T).name()) {}

    MessageType(const MessageType &other) = delete;
    MessageType &operator=(const MessageType &other) = delete;
    MessageType(MessageType &&other) noexcept = default;
    MessageType &operator=(MessageType &&other) noexcept = default;
    ~MessageType() = default;

    std::string get_type_name() const { return type_name_; }

  private:
    std::string type_name_;
  };
} // namespace lwrcl

template <typename T>
struct ParentTypeTraits;

#endif // LWRCL_CYCLONEDDS_HEADER_HPP_
