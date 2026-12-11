#ifndef LWRCL_PUBLISHER_HPP_
#define LWRCL_PUBLISHER_HPP_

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

    bool can_loan_messages() const { return false; }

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

    void publish_impl(const T &message) const
    {
      std::vector<uint8_t> buf = Serialization<T>::serialize_to_vector(message);

      const int64_t seq = seq_.fetch_add(1, std::memory_order_relaxed);
      zenoh_compat::AttachmentData att(seq, zenoh_compat::now_ns(), gid_);

      zenoh::Publisher::PutOptions opts;
      opts.attachment = att.serialize_to_zbytes();
#if defined(Z_FEATURE_UNSTABLE_API)
      if (adv_pub_)
      {
        zenoh::ext::AdvancedPublisher::PutOptions adv_opts;
        adv_opts.put_options = std::move(opts);
        adv_pub_->put(zenoh::Bytes(std::move(buf)), std::move(adv_opts));
        return;
      }
#endif
      pub_->put(zenoh::Bytes(std::move(buf)), std::move(opts));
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
          is_valid_(true)
    {
    }

    LoanedMessage(LoanedMessage &&other) noexcept
        : publisher_(other.publisher_),
          publisher_weak_(std::move(other.publisher_weak_)),
          message_(other.message_),
          is_valid_(other.is_valid_)
    {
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
    bool is_loaned() const { return false; }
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
    }

  private:
    Publisher<T> *publisher_;
    std::weak_ptr<Publisher<T>> publisher_weak_;
    T *message_;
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
    if (loaned_message.get_publisher() != this)
    {
      throw std::runtime_error("Cannot publish loaned message borrowed from a different publisher");
    }
    std::unique_ptr<T> msg(loaned_message.release_ownership());
    if (alive_->load(std::memory_order_acquire) && has_publisher() && msg)
    {
      publish_impl(*msg);
    }
  }
} // namespace lwrcl

#endif // LWRCL_PUBLISHER_HPP_
