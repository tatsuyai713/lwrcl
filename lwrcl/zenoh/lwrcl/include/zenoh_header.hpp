#ifndef LWRCL_ZENOH_HEADER_HPP_
#define LWRCL_ZENOH_HEADER_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <zenoh.hxx>
#include "dds/topic/TopicTraits.hpp"
#include "qos.hpp"
#include "zenoh_type_hashes.hpp"

namespace lwrcl
{
  namespace zenoh_compat
  {
    inline constexpr size_t RMW_GID_SIZE = 16;

    inline size_t get_domain_id()
    {
      const char *env = std::getenv("ROS_DOMAIN_ID");
      if (env == nullptr || env[0] == '\0')
      {
        return 0;
      }
      char *end = nullptr;
      unsigned long val = std::strtoul(env, &end, 10);
      if (end == env || *end != '\0')
      {
        return 0;
      }
      return static_cast<size_t>(val);
    }

    inline std::string strip_slashes(const std::string &str)
    {
      if (str.empty())
      {
        return "";
      }
      size_t start = 0;
      size_t end = str.size();
      while (start < end && str[start] == '/')
      {
        ++start;
      }
      while (end > start && str[end - 1] == '/')
      {
        --end;
      }
      return str.substr(start, end - start);
    }

    inline std::string mangle_name(const std::string &input)
    {
      if (input.empty())
      {
        return "%";
      }
      std::string out = input;
      for (char &c : out)
      {
        if (c == '/')
        {
          c = '%';
        }
      }
      return out;
    }

    inline std::string normalize_fq_name(const std::string &name)
    {
      std::string stripped = strip_slashes(name);
      if (stripped.empty())
      {
        return "/";
      }
      return "/" + stripped;
    }

    inline std::string make_topic_keyexpr(
        size_t domain_id,
        const std::string &fq_topic,
        const std::string &dds_type_name,
        const std::string &type_hash)
    {
      std::string key = std::to_string(domain_id);
      key += '/';
      key += strip_slashes(fq_topic);
      key += '/';
      key += dds_type_name;
      key += '/';
      key += type_hash;
      return key;
    }

    inline std::string make_topic_sub_keyexpr(
        size_t domain_id,
        const std::string &fq_topic,
        const std::string &dds_type_name)
    {
      std::string key = std::to_string(domain_id);
      key += '/';
      key += strip_slashes(fq_topic);
      key += '/';
      key += dds_type_name;
      key += "/*";
      return key;
    }

    // rmw_zenoh_cpp compatible compact QoS string:
    // <Reliability>:<Durability>:<History>,<Depth>:<Deadline>:<Lifespan>:<Liveliness>
    inline std::string qos_to_keyexpr(const QoS &qos)
    {
      // rmw_qos_reliability_policy_e: 1=RELIABLE, 2=BEST_EFFORT
      std::string rel = (qos.get_reliability() == QoS::ReliabilityPolicy::BEST_EFFORT) ? "2" : "";
      // rmw_qos_durability_policy_e: 1=TRANSIENT_LOCAL, 2=VOLATILE
      std::string dur = (qos.get_durability() == QoS::DurabilityPolicy::TRANSIENT_LOCAL) ? "1" : "";
      // rmw_qos_history_policy_e: 1=KEEP_LAST, 2=KEEP_ALL
      std::string hist = (qos.get_history() == QoS::HistoryPolicy::KEEP_ALL) ? "2" : "";
      std::string depth = std::to_string(qos.get_depth());
      return rel + ":" + dur + ":" + hist + "," + depth + ":,:,:,,";
    }

    inline std::string make_liveliness_keyexpr(
        size_t domain_id,
        const std::string &zid_str,
        size_t nid,
        size_t eid,
        const std::string &entity_kind,
        const std::string &ns,
        const std::string &node_name,
        const std::string &fq_topic = "",
        const std::string &dds_type_name = "",
        const std::string &type_hash = "",
        const std::string &qos_str = "")
    {
      std::string key = "@ros2_lv/";
      key += std::to_string(domain_id);
      key += '/';
      key += zid_str;
      key += '/';
      key += std::to_string(nid);
      key += '/';
      key += std::to_string(eid);
      key += '/';
      key += entity_kind;
      key += "/%/"; // enclave
      key += mangle_name(ns.empty() ? "/" : ns);
      key += '/';
      key += node_name;
      if (!fq_topic.empty())
      {
        key += '/';
        key += mangle_name(normalize_fq_name(fq_topic));
        key += '/';
        key += dds_type_name;
        key += '/';
        key += type_hash;
        key += '/';
        key += qos_str;
      }
      return key;
    }

    inline std::array<uint8_t, RMW_GID_SIZE> make_entity_gid(
        const zenoh::Id &zid,
        uint32_t entity_id)
    {
      std::array<uint8_t, RMW_GID_SIZE> gid = zid.bytes();
      gid[12] ^= static_cast<uint8_t>(entity_id & 0xFFu);
      gid[13] ^= static_cast<uint8_t>((entity_id >> 8) & 0xFFu);
      gid[14] ^= static_cast<uint8_t>((entity_id >> 16) & 0xFFu);
      gid[15] ^= static_cast<uint8_t>((entity_id >> 24) & 0xFFu);
      return gid;
    }

    // rmw_zenoh_cpp compatible AttachmentData (sequence_number, source_timestamp, source_gid)
    class AttachmentData
    {
    public:
      AttachmentData(
          int64_t sequence_number,
          int64_t source_timestamp,
          const std::array<uint8_t, RMW_GID_SIZE> &source_gid)
          : sequence_number_(sequence_number),
            source_timestamp_(source_timestamp),
            source_gid_(source_gid)
      {
      }

      explicit AttachmentData(const zenoh::Bytes &bytes)
      {
        zenoh::ext::Deserializer deserializer(bytes);
        sequence_number_ = deserializer.deserialize<int64_t>();
        source_timestamp_ = deserializer.deserialize<int64_t>();
        source_gid_ = deserializer.deserialize<std::array<uint8_t, RMW_GID_SIZE>>();
      }

      int64_t sequence_number() const { return sequence_number_; }
      int64_t source_timestamp() const { return source_timestamp_; }
      const std::array<uint8_t, RMW_GID_SIZE> &source_gid() const { return source_gid_; }

      zenoh::Bytes serialize_to_zbytes() const
      {
        auto serializer = zenoh::ext::Serializer();
        serializer.serialize(sequence_number_);
        serializer.serialize(source_timestamp_);
        serializer.serialize(source_gid_);
        return std::move(serializer).finish();
      }

    private:
      int64_t sequence_number_;
      int64_t source_timestamp_;
      std::array<uint8_t, RMW_GID_SIZE> source_gid_;
    };

    inline int64_t now_ns()
    {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(
                 std::chrono::system_clock::now().time_since_epoch())
          .count();
    }

    // Helper to get DDS-compatible type name from CycloneDDS TopicTraits<T>
    template <typename T>
    inline std::string get_dds_type_name()
    {
      const char *raw = org::eclipse::cyclonedds::topic::TopicTraits<T>::getTypeName();
      return raw ? std::string(raw) : std::string();
    }

    // Convert service type name e.g. "example_interfaces::srv::AddTwoInts"
    // or Request type "example_interfaces::srv::dds_::AddTwoInts_Request_"
    // to DDS service type name "example_interfaces::srv::dds_::AddTwoInts_"
    template <typename RequestT>
    inline std::string get_dds_service_type_name()
    {
      std::string req_name = get_dds_type_name<RequestT>();
      const std::string suffix = "_Request_";
      if (req_name.size() > suffix.size() &&
          req_name.compare(req_name.size() - suffix.size(), suffix.size(), suffix) == 0)
      {
        return req_name.substr(0, req_name.size() - suffix.size()) + "_";
      }
      return req_name;
    }

    // Track remote entity liveliness tokens for a specific @ros2_lv pattern
    class LivelinessCounter
    {
    public:
      LivelinessCounter(zenoh::Session &session, const std::string &pattern)
          : state_(std::make_shared<State>())
      {
        auto st = state_;
        // Query existing tokens first
        try
        {
          session.liveliness_get(
              zenoh::KeyExpr(pattern),
              [st](const zenoh::Reply &reply) {
                if (reply.is_ok())
                {
                  std::lock_guard<std::mutex> lock(st->mtx);
                  st->tokens.insert(std::string(reply.get_ok().get_keyexpr().as_string_view()));
                  st->count.store(static_cast<int32_t>(st->tokens.size()), std::memory_order_relaxed);
                }
              },
              zenoh::closures::none);
        }
        catch (...)
        {
        }

        // Subscribe to liveliness changes
        try
        {
          sub_.emplace(session.liveliness_declare_subscriber(
              zenoh::KeyExpr(pattern),
              [st](const zenoh::Sample &sample) {
                std::lock_guard<std::mutex> lock(st->mtx);
                std::string k(sample.get_keyexpr().as_string_view());
                if (sample.get_kind() == Z_SAMPLE_KIND_PUT)
                {
                  st->tokens.insert(std::move(k));
                }
                else
                {
                  st->tokens.erase(k);
                }
                st->count.store(static_cast<int32_t>(st->tokens.size()), std::memory_order_relaxed);
              },
              zenoh::closures::none));
        }
        catch (...)
        {
        }
      }

      int32_t count() const
      {
        return state_->count.load(std::memory_order_relaxed);
      }

    private:
      struct State
      {
        std::mutex mtx;
        std::unordered_set<std::string> tokens;
        std::atomic<int32_t> count{0};
      };
      std::shared_ptr<State> state_;
      std::optional<zenoh::Subscriber<void>> sub_;
    };
  } // namespace zenoh_compat

  // Shared Zenoh session context (analogous to DDS DomainParticipant)
  class ZenohParticipant
  {
  public:
    ZenohParticipant(size_t domain_id, zenoh::Session &&session)
        : domain_id_(domain_id),
          session_(std::move(session)),
          zid_(session_.get_zid()),
          zid_str_(zid_.to_string())
    {
    }

    zenoh::Session &session() { return session_; }
    const zenoh::Session &session() const { return session_; }
    size_t domain_id() const { return domain_id_; }
    const zenoh::Id &zid() const { return zid_; }
    const std::string &zid_str() const { return zid_str_; }

    uint32_t next_entity_id()
    {
      return next_id_.fetch_add(1, std::memory_order_relaxed);
    }

  private:
    size_t domain_id_;
    zenoh::Session session_;
    zenoh::Id zid_;
    std::string zid_str_;
    std::atomic<uint32_t> next_id_{1};
  };

  using DomainParticipant = ZenohParticipant;

  namespace dds
  {
    using DomainId_t = uint32_t;
  }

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

    static const MemoryManagementPolicy_t PREALLOCATED_WITH_REALLOC_MEMORY_MODE =
        MemoryManagementPolicy_t::PREALLOCATED_WITH_REALLOC_MEMORY_MODE;
  } // namespace rtps

  class MessageType : public std::enable_shared_from_this<MessageType>
  {
  public:
    using SharedPtr = std::shared_ptr<MessageType>;
    MessageType() = default;

    template <typename T>
    explicit MessageType(T *)
        : type_name_(zenoh_compat::get_dds_type_name<T>()),
          type_hash_(zenoh_compat::lookup_type_hash(type_name_))
    {
    }

    MessageType(const MessageType &other) = delete;
    MessageType &operator=(const MessageType &other) = delete;

    MessageType(MessageType &&other) noexcept = default;
    MessageType &operator=(MessageType &&other) noexcept = default;

    ~MessageType() = default;

    const std::string &get_type_name() const { return type_name_; }
    const std::string &get_type_hash() const { return type_hash_; }

  private:
    std::string type_name_;
    std::string type_hash_;
  };
} // namespace lwrcl

template <typename T>
struct ParentTypeTraits;

#endif // LWRCL_ZENOH_HEADER_HPP_
