#ifndef LWRCL_PUBLISHER_HPP_
#define LWRCL_PUBLISHER_HPP_

#include "core/publisher_types.hpp"
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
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
#include "zenoh_header.hpp"

namespace lwrcl
{
  template <typename T>
  class Serialization;

  template <typename T>
  class LoanedMessage;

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
        const std::string &node_name = "lwrcl_node")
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

      const std::string dds_type = zenoh_compat::get_dds_type_name<T>();
      const std::string type_hash = zenoh_compat::get_type_hash<T>();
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
      }
      catch (const std::exception &e)
      {
        cleanup();
        throw std::runtime_error("Failed to create Zenoh publisher: " + std::string(e.what()));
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
      if (!alive_->load(std::memory_order_acquire) || !has_publisher() || !message) return;
      publish_impl(*message);
    }

    void publish(std::unique_ptr<T> message) const
    {
      if (!alive_->load(std::memory_order_acquire) || !has_publisher() || !message) return;
      publish_impl(*message);
    }

    void publish(T &message) const
    {
      if (!alive_->load(std::memory_order_acquire) || !has_publisher()) return;
      publish_impl(message);
    }

    void publish(const T &message) const
    {
      if (!alive_->load(std::memory_order_acquire) || !has_publisher()) return;
      publish_impl(message);
    }

    void publish(LoanedMessage<T> &&loaned_message);

    int32_t get_subscriber_count() const override
    {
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
        cache.max_samples = qos.get_depth() > 0 ? qos.get_depth() : 1;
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

    std::optional<zenoh_shm::Buffer> reserve_shm() const
    {
      if constexpr (zenoh_shm::fixed_size<T> && zenoh_shm::available)
      {
        if (!fixed_cdr_size_)
        {
          // Fixed-size samples can be large (camera frames): keep the probe off the stack.
          auto probe = std::make_unique<T>();
          fixed_cdr_size_ = Serialization<T>::serialized_size(*probe);
        }
        return zenoh_shm::allocate(participant_->session(), fixed_cdr_size_);
      }
      return std::nullopt;
    }

    // Every sample whose size is known up front is serialized straight into
    // the session's shared memory, so peers on the same host map it instead of
    // receiving a copy. Remote peers still get it over the network as CDR.
    void publish_impl(const T &message, std::optional<zenoh_shm::Buffer> shm = std::nullopt) const
    {
      if constexpr (zenoh_shm::sized<T> && zenoh_shm::available)
      {
        const size_t size = Serialization<T>::serialized_size(message);
        if (shm && shm->len() != size) shm.reset();
        if (!shm) shm = zenoh_shm::allocate(participant_->session(), size);
#if defined(Z_FEATURE_SHARED_MEMORY) && defined(Z_FEATURE_UNSTABLE_API)
        if (shm)
        {
          Serialization<T>::serialize_into(message, reinterpret_cast<char *>(shm->data()), size);
          put(zenoh::Bytes(std::move(*shm)));
          return;
        }
#endif
      }
      put(zenoh::Bytes(Serialization<T>::serialize_to_vector(message)));
    }

    void put(zenoh::Bytes &&payload) const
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
      sub_counter_.reset();
      lv_token_.reset();
      pub_.reset();
#if defined(Z_FEATURE_UNSTABLE_API)
      adv_pub_.reset();
#endif
    }

    std::shared_ptr<ZenohParticipant> participant_;
    std::string topic_name_;
    uint32_t entity_id_;
    std::array<uint8_t, zenoh_compat::RMW_GID_SIZE> gid_{};
    mutable std::atomic<int64_t> seq_{0};
    mutable size_t fixed_cdr_size_ = 0;
    std::shared_ptr<std::atomic<bool>> alive_;
    std::optional<zenoh::Publisher> pub_;
#if defined(Z_FEATURE_UNSTABLE_API)
    mutable std::optional<zenoh::ext::AdvancedPublisher> adv_pub_;
#endif
    std::optional<zenoh::LivelinessToken> lv_token_;
    std::unique_ptr<zenoh_compat::LivelinessCounter> sub_counter_;
  };

  template <typename T>
  class LoanedMessage
  {
  public:
    using MessageType = T;

    explicit LoanedMessage(Publisher<T> &publisher)
        : publisher_(&publisher),
          publisher_weak_(publisher.weak_from_this()),
          message_(new T()),
          is_valid_(true),
          shm_(publisher.reserve_shm())
    {
    }

    LoanedMessage(LoanedMessage &&other) noexcept
        : publisher_(other.publisher_),
          publisher_weak_(std::move(other.publisher_weak_)),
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
    bool is_loaned() const { return shm_.has_value(); }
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
        delete message_;
        message_ = nullptr;
        is_valid_ = false;
      }
      shm_.reset();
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
    auto shm = loaned_message.take_shm();
    std::unique_ptr<T> msg(loaned_message.release_ownership());
    if (alive_->load(std::memory_order_acquire) && has_publisher() && msg)
    {
      publish_impl(*msg, std::move(shm));
    }
  }
} // namespace lwrcl

#endif // LWRCL_PUBLISHER_HPP_
