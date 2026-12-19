#ifndef LWRCL_ZENOH_HEADER_HPP_
#define LWRCL_ZENOH_HEADER_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <cstring>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <zenoh.hxx>
#include "dds/topic/TopicTraits.hpp"
#include "core/graph.hpp"
#include "qos.hpp"
#include "zenoh_type_hash.hpp"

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

      // Wire layout (zenoh-ext serializer, as written by rmw_zenoh_cpp):
      // int64 LE sequence | int64 LE timestamp | varint 16 | 16 gid bytes.
      static constexpr size_t kWireSize = 8 + 8 + 1 + RMW_GID_SIZE;

      explicit AttachmentData(const zenoh::Bytes &bytes)
      {
        auto slices = bytes.slice_iter();
        const auto first = slices.next();
        if (first && !slices.next() && first->len == kWireSize && first->data[16] == RMW_GID_SIZE)
        {
          sequence_number_ = load_le64(first->data);
          source_timestamp_ = load_le64(first->data + 8);
          std::memcpy(source_gid_.data(), first->data + 17, RMW_GID_SIZE);
          return;
        }
        zenoh::ext::Deserializer deserializer(bytes);
        sequence_number_ = deserializer.deserialize<int64_t>();
        source_timestamp_ = deserializer.deserialize<int64_t>();
        source_gid_ = deserializer.deserialize<std::array<uint8_t, RMW_GID_SIZE>>();
      }

      int64_t sequence_number() const { return sequence_number_; }
      int64_t source_timestamp() const { return source_timestamp_; }
      const std::array<uint8_t, RMW_GID_SIZE> &source_gid() const { return source_gid_; }

      // Byte-identical to zenoh::ext::Serializer output, without the
      // per-field FFI round trips.
      zenoh::Bytes serialize_to_zbytes() const
      {
        std::vector<uint8_t> out(kWireSize);
        store_le64(out.data(), sequence_number_);
        store_le64(out.data() + 8, source_timestamp_);
        out[16] = static_cast<uint8_t>(RMW_GID_SIZE);
        std::memcpy(out.data() + 17, source_gid_.data(), RMW_GID_SIZE);
        return zenoh::Bytes(std::move(out));
      }

    private:
      static int64_t load_le64(const uint8_t *p)
      {
        uint64_t v = 0;
        for (int i = 7; i >= 0; --i) v = (v << 8) | p[i];
        return static_cast<int64_t>(v);
      }

      static void store_le64(uint8_t *p, int64_t value)
      {
        uint64_t v = static_cast<uint64_t>(value);
        for (int i = 0; i < 8; ++i, v >>= 8) p[i] = static_cast<uint8_t>(v);
      }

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

    // rmw_zenoh_cpp names types the way rmw_dds_common does:
    // "pkg::msg::dds_::Name_". idlc emits that form only when the IDL was
    // written for it; plain IDL ("module pkg { module msg { struct Name") gives
    // "pkg::msg::Name", which is converted here so that user-defined types are
    // keyed exactly like ROS 2 keys them.
    inline std::string to_rmw_type_name(const std::string &raw)
    {
      std::vector<std::string> parts;
      size_t start = 0;
      while (true)
      {
        size_t sep = raw.find("::", start);
        parts.push_back(raw.substr(start, sep == std::string::npos ? std::string::npos : sep - start));
        if (sep == std::string::npos) break;
        start = sep + 2;
      }
      if (parts.size() < 3) return raw;
      for (const auto &p : parts)
      {
        if (p.empty() || p == "dds_") return raw;
      }
      const std::string &kind = parts[parts.size() - 2];
      if (kind != "msg" && kind != "srv" && kind != "action") return raw;

      std::string out;
      for (size_t i = 0; i + 1 < parts.size(); ++i)
      {
        out += parts[i];
        out += "::";
      }
      out += "dds_::";
      out += parts.back();
      out += '_';
      return out;
    }

    // Helper to get DDS-compatible type name from CycloneDDS TopicTraits<T>
    template <typename T>
    inline std::string get_dds_type_name()
    {
      const char *raw = org::eclipse::cyclonedds::topic::TopicTraits<T>::getTypeName();
      return raw ? to_rmw_type_name(raw) : std::string();
    }

    // RIHS01 hash of message type T (computed from the generated type information).
    template <typename T>
    inline std::string get_type_hash()
    {
      return type_hash<T>(get_dds_type_name<T>());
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

    template <typename RequestT, typename ResponseT>
    inline std::string get_service_type_hash()
    {
      return service_type_hash<RequestT, ResponseT>(get_dds_service_type_name<RequestT>());
    }

    // zenoh-c aborts when called after the calling thread's runtime storage is gone, which is the
    // case for static destructors at process exit (a node, publisher or subscription kept in a
    // namespace-scope variable, as in rclcpp's examples). Entities released then are leaked
    // instead of undeclared: the process is ending and the router drops its session anyway.
    inline thread_local bool t_thread_exiting = false;
    struct ThreadExitSentinel
    {
      ~ThreadExitSentinel() { t_thread_exiting = true; }
    };
    // Call on the thread that will exit the process (participant creation does).
    inline void arm_exit_detection()
    {
      thread_local ThreadExitSentinel sentinel;
      (void)sentinel;
    }
    template <class T>
    void release(std::optional<T> &entity)
    {
      if (entity && t_thread_exiting) (void)new std::optional<T>(std::move(entity));
      entity.reset();
    }
    template <class T>
    void release(std::unique_ptr<T> &entity)
    {
      if (entity && t_thread_exiting) (void)entity.release();
      entity.reset();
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

      ~LivelinessCounter() { release(sub_); }
      LivelinessCounter(const LivelinessCounter &) = delete;
      LivelinessCounter &operator=(const LivelinessCounter &) = delete;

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
    // Every @ros2_lv liveliness token of one domain: the ROS graph as rmw_zenoh_cpp nodes (and
    // LWRCL) announce it, local entities included.
    class GraphCache
    {
    public:
      struct Entity
      {
        std::string zid;
        std::string kind; // NN node, MP publisher, MS subscription, SS service, SC client
        std::string node; // fully qualified node name
        std::string topic;
        std::string type; // pkg/msg/Name
        // The other fields of the token (rclcpp's graph API reports them).
        std::string nid;
        std::string eid;
        std::string node_namespace; // "/" or "/ns"
        std::string node_name;
        std::string type_hash; // "RIHS01_<hex>"
        std::string qos;       // rmw_zenoh_cpp's compact QoS string
      };

      // Declares the subscriber and starts the query for the current graph; does not wait for it
      // (see wait_initial()).
      GraphCache(zenoh::Session &session, size_t domain_id) : state_(std::make_shared<State>())
      {
        const std::string pattern = "@ros2_lv/" + std::to_string(domain_id) + "/**";
        auto st = state_;
        try
        {
          sub_.emplace(session.liveliness_declare_subscriber(
              zenoh::KeyExpr(pattern),
              [st](const zenoh::Sample &sample) {
                std::lock_guard<std::mutex> lock(st->mtx);
                std::string key(sample.get_keyexpr().as_string_view());
                if (sample.get_kind() == Z_SAMPLE_KIND_PUT)
                {
                  st->removed.erase(key);
                  st->tokens.insert(std::move(key));
                }
                else
                {
                  st->tokens.erase(key);
                  // Only a reply of the initial query still in flight can bring it back.
                  if (!st->initial_done) st->removed.insert(std::move(key));
                }
              },
              zenoh::closures::none));
        }
        catch (const std::exception &e)
        {
          st->failure = std::string("liveliness subscriber: ") + e.what();
        }
        catch (...)
        {
          st->failure = "liveliness subscriber failed";
        }
        if (!sub_)
        {
          st->initial_done = true;
          return;
        }
        try
        {
          zenoh::Session::LivelinessGetOptions options;
          options.timeout_ms = kInitialQueryMs;
          session.liveliness_get(
              zenoh::KeyExpr(pattern),
              [st](const zenoh::Reply &reply) {
                if (!reply.is_ok()) return;
                std::lock_guard<std::mutex> lock(st->mtx);
                std::string key(reply.get_ok().get_keyexpr().as_string_view());
                if (!st->removed.count(key)) st->tokens.insert(std::move(key));
              },
              [st]() {
                std::lock_guard<std::mutex> lock(st->mtx);
                st->initial_done = true;
                st->removed.clear();
                st->cv.notify_all();
              },
              std::move(options));
        }
        catch (...)
        {
          // Graph changes still arrive through the subscriber; only the initial state is missing.
          std::lock_guard<std::mutex> lock(st->mtx);
          st->initial_done = true;
          st->removed.clear();
        }
      }

      // Waits, at most until deadline, for the reply to the initial query, so the first answer is
      // the graph as it is and not an empty cache. Called without any participant lock.
      void wait_initial(std::chrono::steady_clock::time_point deadline) const
      {
        std::unique_lock<std::mutex> lock(state_->mtx);
        state_->cv.wait_until(lock, deadline, [this]() { return state_->initial_done; });
      }

      // Why the graph cannot be discovered (empty when it can): counts then read 0.
      std::string failure() const
      {
        std::lock_guard<std::mutex> lock(state_->mtx);
        return state_->failure;
      }

      static constexpr int kInitialQueryMs = 1000;

      ~GraphCache() { release(sub_); }
      GraphCache(const GraphCache &) = delete;
      GraphCache &operator=(const GraphCache &) = delete;

      std::vector<Entity> entities() const
      {
        std::vector<std::string> keys;
        {
          std::lock_guard<std::mutex> lock(state_->mtx);
          keys.assign(state_->tokens.begin(), state_->tokens.end());
        }
        std::vector<Entity> result;
        result.reserve(keys.size());
        for (const auto &key : keys)
        {
          Entity e;
          if (parse(key, e)) result.push_back(std::move(e));
        }
        return result;
      }

      static std::string unmangle(std::string name)
      {
        for (char &c : name)
        {
          if (c == '%') c = '/';
        }
        return name;
      }

    private:
      // @ros2_lv/<domain>/<zid>/<nid>/<eid>/<kind>/<enclave>/<ns>/<node>[/<topic>/<type>/<hash>/<qos>]
      static bool parse(const std::string &key, Entity &e)
      {
        std::vector<std::string> parts;
        size_t start = 0;
        while (true)
        {
          const size_t slash = key.find('/', start);
          parts.push_back(key.substr(start, slash == std::string::npos ? std::string::npos : slash - start));
          if (slash == std::string::npos) break;
          start = slash + 1;
        }
        if (parts.size() < 9 || parts[0] != "@ros2_lv") return false;
        e.zid = parts[2];
        e.nid = parts[3];
        e.eid = parts[4];
        e.kind = parts[5];
        std::string ns = unmangle(parts[7]);
        if (ns.empty() || ns.front() != '/') ns.insert(0, "/");
        e.node = (ns == "/" ? "" : ns) + "/" + parts[8];
        e.node_namespace = ns;
        e.node_name = parts[8];
        if (parts.size() >= 11)
        {
          e.topic = unmangle(parts[9]);
          e.type = core::ros_type_name_from_cpp(parts[10]);
        }
        if (parts.size() >= 12) e.type_hash = parts[11];
        if (parts.size() >= 13) e.qos = parts[12];
        return true;
      }

      struct State
      {
        std::mutex mtx;
        std::condition_variable cv;
        bool initial_done = false;
        std::string failure;
        std::set<std::string> tokens;
        std::set<std::string> removed; // deleted while the initial query runs; cleared after it
      };
      std::shared_ptr<State> state_;
      std::optional<zenoh::Subscriber<void>> sub_;
    };
  } // namespace zenoh_compat

  // One Zenoh session plus the entity id counter that goes with it. Entity ids
  // (and the GIDs derived from them) must be unique per session, so the
  // counter lives here rather than in each participant.
  class ZenohSession
  {
  public:
    explicit ZenohSession(zenoh::Session &&session)
        : session_(std::move(session)),
          zid_(session_.get_zid()),
          zid_str_(zid_.to_string())
    {
    }

    ZenohSession(const ZenohSession &) = delete;
    ZenohSession &operator=(const ZenohSession &) = delete;

    zenoh::Session &session() { return session_; }
    const zenoh::Id &zid() const { return zid_; }
    const std::string &zid_str() const { return zid_str_; }
    uint32_t next_entity_id() { return next_id_.fetch_add(1, std::memory_order_relaxed); }

  private:
    zenoh::Session session_;
    zenoh::Id zid_;
    std::string zid_str_;
    std::atomic<uint32_t> next_id_{1};
  };

  // Zenoh session context for one ROS domain (analogous to a DDS DomainParticipant).
  // Like rmw_zenoh_cpp (one session per context), all nodes of a process share
  // a single session; use get_default() to obtain it.
  class ZenohParticipant
  {
  public:
    ZenohParticipant(size_t domain_id, zenoh::Session &&session)
        : domain_id_(domain_id),
          session_(std::make_shared<ZenohSession>(std::move(session)))
    {
      zenoh_compat::arm_exit_detection();
    }

    ZenohParticipant(size_t domain_id, std::shared_ptr<ZenohSession> session)
        : domain_id_(domain_id),
          session_(std::move(session))
    {
      if (!session_) throw std::invalid_argument("ZenohSession pointer must not be null");
      zenoh_compat::arm_exit_detection();
    }

    // Process-wide participant for domain_id, sharing one Zenoh session that is
    // opened from the environment (ZENOH_SESSION_CONFIG_URI, ZENOH_ROUTER,
    // ZENOH_CONFIG_OVERRIDE) on first use and closed when the last user is gone.
    static std::shared_ptr<ZenohParticipant> get_default(size_t domain_id);

    zenoh::Session &session() { return session_->session(); }
    const zenoh::Session &session() const { return session_->session(); }
    size_t domain_id() const { return domain_id_; }
    const zenoh::Id &zid() const { return session_->zid(); }
    const std::string &zid_str() const { return session_->zid_str(); }
    uint32_t next_entity_id() { return session_->next_entity_id(); }

    // The domain's ROS graph, discovered on first use and kept up to date afterwards. The first
    // calls wait (without graph_mutex_) for the initial query, at most about 1.1 s in all; later
    // calls do not wait. If discovery is impossible, counts read 0 and this says so on stderr
    // (at most once a minute).
    std::shared_ptr<zenoh_compat::GraphCache> graph()
    {
      std::shared_ptr<zenoh_compat::GraphCache> graph;
      std::chrono::steady_clock::time_point deadline;
      {
        std::lock_guard<std::mutex> lock(graph_mutex_);
        if (!graph_)
        {
          graph_ = std::make_shared<zenoh_compat::GraphCache>(session(), domain_id_);
          graph_deadline_ = std::chrono::steady_clock::now() +
                            std::chrono::milliseconds(zenoh_compat::GraphCache::kInitialQueryMs + 100);
        }
        graph = graph_;
        deadline = graph_deadline_;
      }
      if (std::chrono::steady_clock::now() < deadline) graph->wait_initial(deadline);
      report_graph_failure(*graph);
      return graph;
    }

  private:
    void report_graph_failure(const zenoh_compat::GraphCache &graph)
    {
      const int64_t now = std::chrono::duration_cast<std::chrono::seconds>(
                              std::chrono::steady_clock::now().time_since_epoch()).count();
      int64_t last = graph_failure_reported_.load(std::memory_order_relaxed);
      if (last != 0 && now - last < 60) return;
      const std::string failure = graph.failure();
      if (failure.empty()) return;
      if (!graph_failure_reported_.compare_exchange_strong(last, now == 0 ? 1 : now, std::memory_order_relaxed)) return;
      std::cerr << "[lwrcl/zenoh] ROS graph discovery is unavailable (" << failure
                << "); graph queries such as count_subscribers() return 0" << std::endl;
    }

  public:

  private:
    size_t domain_id_;
    std::shared_ptr<ZenohSession> session_;
    std::mutex graph_mutex_;
    std::shared_ptr<zenoh_compat::GraphCache> graph_;
    std::chrono::steady_clock::time_point graph_deadline_{};
    std::atomic<int64_t> graph_failure_reported_{0};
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
          type_hash_(zenoh_compat::get_type_hash<T>())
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
