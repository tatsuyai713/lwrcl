#ifndef LWRCL_PUBLISHER_HPP_
#define LWRCL_PUBLISHER_HPP_

#include "core/publisher_types.hpp"
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <new>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <variant>
#include <vector>

#include "qos.hpp"
#include "serialized_message.hpp"
#include "core/native_graph.hpp"
#include "zenoh_header.hpp"
#include "zenoh_generic.hpp"

namespace lwrcl
{
  template <typename T>
  class Serialization;

  template <typename T>
  class LoanedMessage;

  namespace zenoh_compat
  {
    using HeapBuffer = std::unique_ptr<uint8_t, decltype(&std::free)>;

    // One spare per publisher. A contended slot is treated as a cache miss;
    // neither the publisher nor Zenoh's release thread waits for the other.
    class HeapCache
    {
      std::mutex mutex_;
      HeapBuffer spare_{nullptr, &std::free};
      size_t size_ = 0;

    public:
      static bool eligible(size_t size) { return size >= 64 * 1024 && size <= 1024 * 1024; }

      HeapBuffer take(size_t size) noexcept
      {
        HeapBuffer buffer(nullptr, &std::free);
        if (mutex_.try_lock())
        {
          std::lock_guard<std::mutex> lock(mutex_, std::adopt_lock);
          if (size == size_) buffer.swap(spare_);
        }
        return buffer;
      }

      void recycle(HeapBuffer buffer, size_t size) noexcept
      {
        if (eligible(size) && mutex_.try_lock())
        {
          std::lock_guard<std::mutex> lock(mutex_, std::adopt_lock);
          spare_.swap(buffer);
          size_ = size;
        }
      }
    };

    template<class T>
    zenoh::Bytes encode_heap_payload(const T &message, size_t size,
                                     const std::shared_ptr<HeapCache> &cache = {})
    {
      if (!size) return zenoh::Bytes();
      HeapBuffer owner(nullptr, &std::free);
      if (cache) owner = cache->take(size);
      // Always clear all bytes before serialization, including CDR padding.
      if (owner) std::memset(owner.get(), 0, size);
      else owner.reset(static_cast<uint8_t *>(std::calloc(size, 1)));
      if (!owner) throw std::bad_alloc();
      auto *data = owner.get();
      Serialization<T>::serialize_into(message, reinterpret_cast<char *>(data), size);
      if (cache)
      {
        // Only the last Zenoh clone may return a buffer. Never retain a
        // publisher or dereference it from a delayed transport callback.
        return zenoh::Bytes(data, size, [owner = std::move(owner), size,
            weak = std::weak_ptr<HeapCache>(cache)](uint8_t *) mutable noexcept {
          if (auto slot = weak.lock()) slot->recycle(std::move(owner), size);
        });
      }
      // The owner also cleans up if constructing the Zenoh drop context
      // throws. Only the last clone releases the storage after a successful put.
      return zenoh::Bytes(data, size, [owner = std::move(owner)](uint8_t *) mutable noexcept {
        owner.reset();
      });
    }
  } // namespace zenoh_compat

  namespace zenoh_shm
  {
    // Fixed-size IDL types: the CDR size never changes and the C++ object holds
    // no pointers. Their samples go through Zenoh shared memory on the same host.
    template <typename T, typename = void>
    inline constexpr bool fixed_size = false;
    template <typename T>
    inline constexpr bool fixed_size<T, std::void_t<decltype(
        org::eclipse::cyclonedds::topic::TopicTraits<T>::isConstantSerializedSize())>> =
        org::eclipse::cyclonedds::topic::TopicTraits<T>::isSelfContained() &&
        org::eclipse::cyclonedds::topic::TopicTraits<T>::isConstantSerializedSize();

    // Generated types can be written straight into a buffer of known size.
    // Hand-written Serialization specializations may only offer serialize_to_vector.
    template <typename T, typename = void>
    inline constexpr bool sized = false;
    template <typename T>
    inline constexpr bool sized<T, std::void_t<
        decltype(Serialization<T>::serialized_size(std::declval<const T &>())),
        decltype(Serialization<T>::serialize_into(std::declval<const T &>(), std::declval<char *>(), size_t{}))>> = true;

#if defined(Z_FEATURE_SHARED_MEMORY) && defined(Z_FEATURE_UNSTABLE_API)
    inline constexpr bool available = true;
    using Buffer = zenoh::ZShmMut;

    // A session can have a local provider even when all remote transports
    // require inline payloads. Older Zenoh versions lack the capability API
    // and continue to use the configured provider directly.
    template<class Session, class = void>
    struct TransportSupport
    {
      static bool may_use_shm(const Session &) { return true; }
    };

    template<class Session>
    struct TransportSupport<Session, std::void_t<decltype(std::declval<const Session &>()
        .get_transports(std::declval<zenoh::ZResult *>()).front().is_shm())>>
    {
      // Only one sender probes per interval. All others use the previous
      // hint without taking the session lock or constructing a peer list.
      // A reconnect during this interval remains safe: Zenoh accepts both
      // ordinary CDR bytes and SHM, and handles transport conversion itself.
      using Clock = std::chrono::steady_clock;
      bool may_use_shm(const Session &session, Clock::time_point now = Clock::now())
      {
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count();
        auto deadline = next_check_.load(std::memory_order_relaxed);
        if (ms >= deadline && next_check_.compare_exchange_strong(deadline, ms + 250, std::memory_order_relaxed))
          allowed_.store(probe(session), std::memory_order_relaxed);
        return allowed_.load(std::memory_order_relaxed);
      }

    private:
      std::atomic<int64_t> next_check_{INT64_MIN};
      std::atomic<bool> allowed_{true};

      static bool probe(const Session &session)
      {
        try
        {
          zenoh::ZResult status = Z_OK;
          const auto peers = session.get_transports(&status);
          if (status != Z_OK || peers.empty()) return true;
          for (const auto &peer : peers)
            if (peer.is_shm()) return true;
          return false;
        }
        catch (const std::exception &) { return true; }
      }
    };

    // Never blocks: without free shared memory (disabled in the session
    // config, still starting or pool full) the caller falls back to the heap.
    inline std::optional<Buffer> allocate(const zenoh::Session &session, size_t size)
    {
      auto state = session.obtain_shm_provider(false);
      auto *provider = std::get_if<zenoh::SharedShmProvider>(&state);
      if (!provider) return std::nullopt;
      auto result = provider->shm_provider().alloc_gc_defrag(size);
      auto *buffer = std::get_if<zenoh::ZShmMut>(&result);
      // Exact size: receivers always get the whole buffer as the payload.
      if (!buffer || buffer->len() != size) return std::nullopt;
      return std::move(*buffer);
    }

    // False when the session config turned shared memory off.
    inline bool enabled(const zenoh::Session &session)
    {
      auto state = session.obtain_shm_provider(false);
      auto *not_ready = std::get_if<zenoh::ShmProviderNotReadyState>(&state);
      return !not_ready || *not_ready != zenoh::ShmProviderNotReadyState::SHM_PROVIDER_DISABLED;
    }
#else
    inline constexpr bool available = false;
    struct Buffer
    {
      uint8_t *data() { return nullptr; }
      size_t len() const { return 0; }
    };
    inline std::optional<Buffer> allocate(const zenoh::Session &, size_t) { return std::nullopt; }
    inline bool enabled(const zenoh::Session &) { return false; }
#endif
  } // namespace zenoh_shm

  template <typename T>
  class Publisher : public IPublisher, public std::enable_shared_from_this<Publisher<T>>
  {
  public:
    using SharedPtr = std::shared_ptr<Publisher<T>>;

    Publisher(
        std::shared_ptr<ZenohParticipant> participant,
        const std::string &topic_name,
        const QoS &qos,
        size_t node_id = 0,
        const std::string &node_namespace = "/",
        const std::string &node_name = "lwrcl_node",
        const zenoh_compat::TopicType *type = nullptr)
        : IPublisher(),
          std::enable_shared_from_this<Publisher<T>>(),
          participant_(std::move(participant)),
          topic_name_(topic_name),
          entity_id_(participant_ ? participant_->next_entity_id() : 0),
          alive_(std::make_shared<std::atomic<bool>>(true))
    {
      if (!participant_)
      {
        throw std::invalid_argument("ZenohParticipant pointer must not be null");
      }

      const zenoh_compat::TopicType topic_type = zenoh_compat::topic_type<T>(type);
      const std::string &dds_type = topic_type.dds_name;
      const std::string &type_hash = topic_type.hash;
      const size_t domain_id = participant_->domain_id();
      gid_ = zenoh_compat::make_entity_gid(participant_->zid(), entity_id_);

      const std::string key_str = zenoh_compat::make_topic_keyexpr(
          domain_id, topic_name_, dds_type, type_hash);

      try
      {
        declare_publisher(key_str, qos);

        const std::string lv_key = zenoh_compat::make_liveliness_keyexpr(
            domain_id,
            participant_->zid_str(),
            node_id,
            entity_id_,
            "MP",
            node_namespace,
            node_name,
            topic_name_,
            dds_type,
            type_hash,
            zenoh_compat::qos_to_keyexpr(qos));
        lv_token_.emplace(participant_->session().liveliness_declare_token(
            zenoh::KeyExpr(lv_key)));

        // Monitor matching subscriptions on @ros2_lv/<domain>/*/*/*/MS/*/*/*/<mangled_topic>/**
        const std::string sub_pattern =
            "@ros2_lv/" + std::to_string(domain_id) + "/*/*/*/MS/*/*/*/" +
            zenoh_compat::mangle_name(zenoh_compat::normalize_fq_name(topic_name_)) + "/**";
        sub_counter_ = std::make_unique<zenoh_compat::LivelinessCounter>(
            participant_->session(), sub_pattern);

        if constexpr (std::is_same<T, SerializedMessage>::value)
        {
          if (type_hash == zenoh_compat::unknown_type_hash())
          {
            watch_for_type_hash(dds_type, qos, node_id, node_namespace, node_name);
          }
        }
      }
      catch (const std::exception &e)
      {
        cleanup();
        throw std::runtime_error("Failed to create Zenoh publisher: " + std::string(e.what()));
      }
    }

    // A publisher of a node on a Native IPC graph (see core/native_graph.hpp).
    Publisher(std::shared_ptr<detail::NativePublisher<T>> native, const std::string &topic_name)
        : IPublisher(),
          std::enable_shared_from_this<Publisher<T>>(),
          topic_name_(topic_name),
          entity_id_(0),
          alive_(std::make_shared<std::atomic<bool>>(true)),
          native_(std::move(native))
    {
      if (!native_) throw std::invalid_argument("Missing Native publisher");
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
      if (native_)
      {
        if (message) native_->publish(std::shared_ptr<const T>(message));
        return;
      }
      if (!alive_->load(std::memory_order_acquire) || !has_publisher() || !message) return;
      publish_impl(*message);
    }

    void publish(std::unique_ptr<T> message) const
    {
      if (native_)
      {
        if (message) native_->publish(std::move(message));
        return;
      }
      if (!alive_->load(std::memory_order_acquire) || !has_publisher() || !message) return;
      publish_impl(*message);
    }

    void publish(T &message) const
    {
      publish(static_cast<const T &>(message));
    }

    void publish(const T &message) const
    {
      if (native_) return publish_native(message);
      if (!alive_->load(std::memory_order_acquire) || !has_publisher()) return;
      publish_impl(message);
    }

    void publish(LoanedMessage<T> &&loaned_message);

    // rclcpp: publishes CDR bytes (4-byte encapsulation header + payload) as a sample of T.
    template <typename U = T, std::enable_if_t<!std::is_same<U, SerializedMessage>::value, int> = 0>
    void publish(const SerializedMessage &serialized) const
    {
      const auto &raw = serialized.checked_buffer();
      if (native_)
      {
        auto message = std::make_unique<T>();
        Serialization<T>::deserialize_message(&serialized, message.get());
        native_->publish(std::move(message));
        return;
      }
      if (!alive_->load(std::memory_order_acquire) || !has_publisher()) return;
      if (!raw.buffer || raw.length < 4) throw std::invalid_argument("SerializedMessage holds no CDR sample");
      put(zenoh::Bytes(std::vector<uint8_t>(raw.buffer, raw.buffer + raw.length)));
    }

    int32_t get_subscriber_count() const override
    {
      if (native_) return native_->subscription_count();
      return sub_counter_ ? sub_counter_->count() : 0;
    }

    int32_t get_subscription_count() const
    {
      return get_subscriber_count();
    }

    std::string get_topic_name() const { return topic_name_; }

    // True for fixed-size types when zenoh-c has shared memory. Each loan
    // reserves a shared-memory buffer; the sample is written into it as CDR,
    // so rmw_zenoh_cpp peers read the same wire format. Receivers on the same
    // host deserialize straight from the mapped buffer.
    bool can_loan_messages() const
    {
      if (native_) return native_->can_loan_messages();
      return zenoh_shm::fixed_size<T> && zenoh_shm::available && has_publisher() &&
             zenoh_shm::enabled(participant_->session());
    }

    LoanedMessage<T> borrow_loaned_message();

  private:
    // Mirrors rmw_zenoh_cpp: only RELIABLE + KEEP_ALL may block the writer,
    // everything else drops under congestion. TRANSIENT_LOCAL publishers keep
    // the last `depth` samples in an AdvancedPublisher cache that late-joining
    // (advanced) subscribers query, which is how rmw_zenoh_cpp implements it.
    void declare_publisher(const std::string &key_str, const QoS &qos)
    {
      zenoh::Session::PublisherOptions pub_opts;
      const bool reliable = qos.get_reliability() != QoS::ReliabilityPolicy::BEST_EFFORT;
      const bool keep_all = qos.get_history() == QoS::HistoryPolicy::KEEP_ALL;
      pub_opts.congestion_control =
          (reliable && keep_all) ? Z_CONGESTION_CONTROL_BLOCK : Z_CONGESTION_CONTROL_DROP;
#if defined(Z_FEATURE_UNSTABLE_API)
      pub_opts.reliability = reliable ? Z_RELIABILITY_RELIABLE : Z_RELIABILITY_BEST_EFFORT;
      if (qos.get_durability() == QoS::DurabilityPolicy::TRANSIENT_LOCAL)
      {
        zenoh::ext::SessionExt::AdvancedPublisherOptions adv_opts;
        adv_opts.publisher_options = std::move(pub_opts);
        zenoh::ext::SessionExt::AdvancedPublisherOptions::CacheOptions cache;
        // KEEP_ALL has depth zero. Bound late-joiner storage like the in-process transport.
        constexpr size_t keep_all_cache_limit = 100;
        cache.max_samples = keep_all ? keep_all_cache_limit : (qos.get_depth() ? qos.get_depth() : 1);
        adv_opts.cache = cache;
        adv_opts.publisher_detection = true;
        zenoh::ZResult err = Z_OK;
        auto adv = participant_->session().ext().declare_advanced_publisher(
            zenoh::KeyExpr(key_str), std::move(adv_opts), &err);
        if (err == Z_OK)
        {
          adv_pub_.emplace(std::move(adv));
          return;
        }
        // Typically "timestamping" is disabled in a user-supplied session config.
        std::cerr << "[lwrcl/zenoh] TRANSIENT_LOCAL publisher on " << topic_name_
                  << " fell back to VOLATILE (enable \"timestamping\" in the Zenoh config)" << std::endl;
        pub_opts = zenoh::Session::PublisherOptions();
        pub_opts.congestion_control =
            (reliable && keep_all) ? Z_CONGESTION_CONTROL_BLOCK : Z_CONGESTION_CONTROL_DROP;
        pub_opts.reliability = reliable ? Z_RELIABILITY_RELIABLE : Z_RELIABILITY_BEST_EFFORT;
      }
#endif
      pub_.emplace(participant_->session().declare_publisher(
          zenoh::KeyExpr(key_str), std::move(pub_opts)));
    }

    friend class LoanedMessage<T>;

    // Native graph: the sample a const subscription callback is running with is shared, not
    // copied (see detail::CurrentSampleScope); any other is copied, as publish(const T&) must.
    void publish_native(const T &message) const
    {
      if (auto shared = detail::shared_current_sample(message)) native_->publish(std::move(shared));
      else native_->publish(std::make_unique<T>(message));
    }

    static size_t wire_size(const T &message)
    {
      if constexpr (zenoh_shm::fixed_size<T>)
      {
        // Only IDL types explicitly marked constant-size by TopicTraits.
        // Function-local initialization also covers concurrent loan requests.
        static const size_t size = Serialization<T>::serialized_size(message);
        return size;
      }
      else return Serialization<T>::serialized_size(message);
    }

    std::optional<zenoh_shm::Buffer> reserve_shm(const T &message) const
    {
      if constexpr (zenoh_shm::fixed_size<T> && zenoh_shm::available && zenoh_shm::sized<T>)
        return zenoh_shm::allocate(participant_->session(), wire_size(message));
      return std::nullopt;
    }

    // For small ordinary samples, avoid activating the session's SHM pool
    // and watchdogs. Always honor an explicitly reserved loan.
    void publish_impl(const T &message, [[maybe_unused]] std::optional<zenoh_shm::Buffer> shm = std::nullopt) const
    {
      if constexpr (zenoh_shm::sized<T>)
      {
        const size_t size = wire_size(message);
#if defined(Z_FEATURE_SHARED_MEMORY) && defined(Z_FEATURE_UNSTABLE_API)
        if (shm && shm->len() != size) shm.reset();
        constexpr size_t shm_threshold = 4096;
        if (!shm && size >= shm_threshold)
        {
          const auto &session = participant_->session();
          // Keep fixed-size loans and their ordinary publish path unchanged.
          if (zenoh_shm::fixed_size<T> || transport_support_.may_use_shm(session))
            shm = zenoh_shm::allocate(session, size);
        }
        if (shm)
        {
          Serialization<T>::serialize_into(message, reinterpret_cast<char *>(shm->data()), size);
          put(zenoh::Bytes(std::move(*shm)));
          return;
        }
#endif
        // Reuse the sizing pass when a pool is disabled, unavailable or full.
        if (zenoh_compat::HeapCache::eligible(size))
        {
          std::call_once(heap_init_, [this] { heap_cache_ = std::make_shared<zenoh_compat::HeapCache>(); });
          put(zenoh_compat::encode_heap_payload(message, size, heap_cache_));
        }
        else put(zenoh_compat::encode_heap_payload(message, size));
      }
      else put(zenoh::Bytes(Serialization<T>::serialize_to_vector(message)));
    }

    void put(zenoh::Bytes &&payload) const
    {
      if constexpr (std::is_same<T, SerializedMessage>::value)
      {
        // Generic publisher still keyed with the all-zero hash: switch to the hash a peer
        // announced. Only such publishers take this lock, and only until they switched.
        if (late_hash_ && !late_hash_->done.load(std::memory_order_acquire))
        {
          std::lock_guard<std::mutex> lock(late_hash_->publish_mutex);
          const_cast<Publisher *>(this)->adopt_type_hash();
          put_now(std::move(payload));
          return;
        }
      }
      put_now(std::move(payload));
    }

    // Generic publishers whose type hash was unknown at creation (see zenoh_generic.hpp).
    struct LateHash
    {
      std::mutex publish_mutex;
      std::atomic<bool> done{false};
      std::mutex hash_mutex;
      std::string hash;  // guarded by hash_mutex
      std::string dds_type;
      QoS qos;
      size_t node_id = 0;
      std::string node_namespace;
      std::string node_name;
      std::optional<zenoh::Subscriber<void>> watch;
    };

    void watch_for_type_hash(const std::string &dds_type, const QoS &qos, size_t node_id,
                             const std::string &node_namespace, const std::string &node_name)
    {
      auto late = std::make_shared<LateHash>();
      late->dds_type = dds_type;
      late->qos = qos;
      late->node_id = node_id;
      late->node_namespace = node_namespace;
      late->node_name = node_name;
      std::weak_ptr<LateHash> weak = late;
      zenoh::Session::LivelinessSubscriberOptions options;
      options.history = true;
      late->watch.emplace(participant_->session().liveliness_declare_subscriber(
          zenoh::KeyExpr(zenoh_compat::topic_type_liveliness_pattern(participant_->domain_id(), topic_name_, dds_type)),
          [weak](const zenoh::Sample &sample) {
            if (sample.get_kind() != Z_SAMPLE_KIND_PUT) return;
            auto late = weak.lock();
            if (!late) return;
            std::string hash = zenoh_compat::hash_of_liveliness_key(std::string(sample.get_keyexpr().as_string_view()));
            if (hash.empty()) return;
            std::lock_guard<std::mutex> lock(late->hash_mutex);
            if (late->hash.empty()) late->hash = std::move(hash);
          },
          zenoh::closures::none, std::move(options)));
      late_hash_ = std::move(late);
    }

    // Called with late_hash_->publish_mutex held.
    void adopt_type_hash()
    {
      std::string hash;
      {
        std::lock_guard<std::mutex> lock(late_hash_->hash_mutex);
        hash = late_hash_->hash;
      }
      if (hash.empty()) return;
      const auto &late = *late_hash_;
      const size_t domain_id = participant_->domain_id();
      zenoh_compat::release(lv_token_);
      zenoh_compat::release(pub_);
#if defined(Z_FEATURE_UNSTABLE_API)
      zenoh_compat::release(adv_pub_);
#endif
      declare_publisher(zenoh_compat::make_topic_keyexpr(domain_id, topic_name_, late.dds_type, hash), late.qos);
      lv_token_.emplace(participant_->session().liveliness_declare_token(zenoh::KeyExpr(
          zenoh_compat::make_liveliness_keyexpr(domain_id, participant_->zid_str(), late.node_id, entity_id_, "MP",
                                                late.node_namespace, late.node_name, topic_name_, late.dds_type, hash,
                                                zenoh_compat::qos_to_keyexpr(late.qos)))));
      late_hash_->done.store(true, std::memory_order_release);
    }

    void put_now(zenoh::Bytes &&payload) const
    {
      const int64_t seq = seq_.fetch_add(1, std::memory_order_relaxed);
      zenoh_compat::AttachmentData att(seq, zenoh_compat::now_ns(), gid_);

      zenoh::Publisher::PutOptions opts;
      opts.attachment = att.serialize_to_zbytes();
#if defined(Z_FEATURE_UNSTABLE_API)
      if (adv_pub_)
      {
        zenoh::ext::AdvancedPublisher::PutOptions adv_opts;
        adv_opts.put_options = std::move(opts);
        adv_pub_->put(std::move(payload), std::move(adv_opts));
        return;
      }
#endif
      pub_->put(std::move(payload), std::move(opts));
    }

    bool has_publisher() const
    {
#if defined(Z_FEATURE_UNSTABLE_API)
      if (adv_pub_) return true;
#endif
      return pub_.has_value();
    }

    void cleanup()
    {
      if (!alive_->exchange(false, std::memory_order_acq_rel))
      {
        return;
      }
      if (late_hash_) zenoh_compat::release(late_hash_->watch);
      zenoh_compat::release(sub_counter_);
      zenoh_compat::release(lv_token_);
      zenoh_compat::release(pub_);
#if defined(Z_FEATURE_UNSTABLE_API)
      zenoh_compat::release(adv_pub_);
#endif
    }

    std::shared_ptr<ZenohParticipant> participant_;
    std::string topic_name_;
    uint32_t entity_id_;
    std::array<uint8_t, zenoh_compat::RMW_GID_SIZE> gid_{};
    mutable std::atomic<int64_t> seq_{0};
    mutable std::once_flag heap_init_;
    mutable std::shared_ptr<zenoh_compat::HeapCache> heap_cache_;
#if defined(Z_FEATURE_SHARED_MEMORY) && defined(Z_FEATURE_UNSTABLE_API)
    mutable zenoh_shm::TransportSupport<zenoh::Session> transport_support_;
#endif
    std::shared_ptr<std::atomic<bool>> alive_;
    std::optional<zenoh::Publisher> pub_;
#if defined(Z_FEATURE_UNSTABLE_API)
    mutable std::optional<zenoh::ext::AdvancedPublisher> adv_pub_;
#endif
    std::optional<zenoh::LivelinessToken> lv_token_;
    std::unique_ptr<zenoh_compat::LivelinessCounter> sub_counter_;
    std::shared_ptr<LateHash> late_hash_;
    std::shared_ptr<detail::NativePublisher<T>> native_;
  };

  template <typename T>
  class LoanedMessage
  {
  public:
    using MessageType = T;

    explicit LoanedMessage(Publisher<T> &publisher)
        : publisher_(&publisher),
          publisher_weak_(publisher.weak_from_this()),
          native_(publisher.native_ ? publisher.native_->borrow() : nullptr),
          message_(native_ ? &native_->get() : nullptr),
          is_valid_(true)
    {
      if (!native_)
      {
        auto owned = std::make_unique<T>();
        shm_ = publisher.reserve_shm(*owned);
        message_ = owned.release();
      }
    }

    LoanedMessage(LoanedMessage &&other) noexcept
        : publisher_(other.publisher_),
          publisher_weak_(std::move(other.publisher_weak_)),
          native_(std::move(other.native_)),
          message_(other.message_),
          is_valid_(other.is_valid_),
          shm_(std::move(other.shm_))
    {
      other.shm_.reset();
      other.publisher_ = nullptr;
      other.message_ = nullptr;
      other.is_valid_ = false;
    }

    LoanedMessage &operator=(LoanedMessage &&other) noexcept
    {
      if (this != &other)
      {
        release();
        publisher_ = other.publisher_;
        publisher_weak_ = std::move(other.publisher_weak_);
        native_ = std::move(other.native_);
        message_ = other.message_;
        is_valid_ = other.is_valid_;
        shm_ = std::move(other.shm_);
        other.shm_.reset();
        other.publisher_ = nullptr;
        other.message_ = nullptr;
        other.is_valid_ = false;
      }
      return *this;
    }

    ~LoanedMessage() { release(); }

    LoanedMessage(const LoanedMessage &) = delete;
    LoanedMessage &operator=(const LoanedMessage &) = delete;

    T &get()
    {
      if (!is_valid_ || !message_) throw std::runtime_error("Attempting to access invalid loaned message");
      return *message_;
    }

    const T &get() const
    {
      if (!is_valid_ || !message_) throw std::runtime_error("Attempting to access invalid loaned message");
      return *message_;
    }

    T *operator->() { return &get(); }
    const T *operator->() const { return &get(); }
    T &operator*() { return get(); }
    const T &operator*() const { return get(); }

    bool is_valid() const { return is_valid_ && message_ != nullptr && !publisher_weak_.expired(); }
    // True when the sample owns a Zenoh shared-memory buffer.
    bool is_loaned() const { return shm_.has_value() || (native_ && native_->is_loaned()); }
    Publisher<T> *get_publisher() const { return publisher_; }

    T *release_ownership()
    {
      T *tmp = message_;
      message_ = nullptr;
      is_valid_ = false;
      return tmp;
    }

    void release()
    {
      if (is_valid_ && message_)
      {
        if (!native_) delete message_;
        message_ = nullptr;
        is_valid_ = false;
      }
      native_.reset();
      shm_.reset();
    }

    std::unique_ptr<detail::NativeLoan<T>> take_native()
    {
      message_ = nullptr;
      is_valid_ = false;
      return std::move(native_);
    }

    std::optional<zenoh_shm::Buffer> take_shm()
    {
      auto out = std::move(shm_);
      shm_.reset();
      return out;
    }

  private:
    Publisher<T> *publisher_;
    std::weak_ptr<Publisher<T>> publisher_weak_;
    std::unique_ptr<detail::NativeLoan<T>> native_;  // a node on a Native IPC graph: owns message_
    T *message_;
    bool is_valid_;
    std::optional<zenoh_shm::Buffer> shm_;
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
    if (loaned_message.get_publisher() != this)
    {
      throw std::runtime_error("Cannot publish loaned message borrowed from a different publisher");
    }
    if (native_)
    {
      native_->publish(loaned_message.take_native());
      return;
    }
    auto shm = loaned_message.take_shm();
    std::unique_ptr<T> msg(loaned_message.release_ownership());
    if (alive_->load(std::memory_order_acquire) && has_publisher() && msg)
    {
      publish_impl(*msg, std::move(shm));
    }
  }
} // namespace lwrcl

#endif // LWRCL_PUBLISHER_HPP_
