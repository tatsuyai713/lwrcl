#ifndef LWRCL_SUBSCRIBER_HPP_
#define LWRCL_SUBSCRIBER_HPP_

#include "callback_helpers.hpp"
#include "core/callback_group.hpp"
#include "core/message_queue.hpp"
#include "core/native_graph.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <cstdint>
#include <deque>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "qos.hpp"
#include "serialized_message.hpp"
#include "zenoh_header.hpp"
#include "zenoh_generic.hpp"

#define MAX_POLLABLE_BUFFER_SIZE 100

namespace lwrcl
{
  bool ok(void);

  template <typename T>
  class Serialization;

#include "core/subscription_loan.inc"

  inline size_t pollable_buffer_bound(const QoS &qos)
  {
    if (qos.get_history() == QoS::HistoryPolicy::KEEP_ALL || qos.get_depth() == 0)
    {
      return MAX_POLLABLE_BUFFER_SIZE;
    }
    return qos.get_depth();
  }

  template <typename T>
  class SubscriberWaitSet
  {
  public:
    SubscriberWaitSet(
        std::function<void(std::shared_ptr<T>)> callback_function,
        std::shared_ptr<std::mutex> node_mutex,
        size_t buffer_bound = MAX_POLLABLE_BUFFER_SIZE)
        : callback_function_(std::move(callback_function)),
          node_mutex_(std::move(node_mutex)),
          stop_flag_(false),
          buffer_bound_(buffer_bound > 0 ? buffer_bound : 1)
    {
    }

    ~SubscriberWaitSet() { stop(); }

    SubscriberWaitSet(const SubscriberWaitSet &) = delete;
    SubscriberWaitSet &operator=(const SubscriberWaitSet &) = delete;
    SubscriberWaitSet(SubscriberWaitSet &&) = delete;
    SubscriberWaitSet &operator=(SubscriberWaitSet &&) = delete;

    void start()
    {
      stop_flag_.store(false, std::memory_order_release);
      if (!waitset_thread_.joinable())
      {
        waitset_thread_ = std::thread(&SubscriberWaitSet::waitset_loop, this);
      }
    }

    void stop()
    {
      // Set the flag under queue_mutex_: waitset_loop() checks it in the
      // queue_cv_ predicate under that mutex and then waits without a timeout.
      // Without the lock the store and notify can fall between the waiter's
      // check and its wait, the wakeup is lost and join() below never returns.
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        stop_flag_.store(true, std::memory_order_release);
      }
      queue_cv_.notify_all();
      if (waitset_thread_.joinable())
      {
        if (waitset_thread_.get_id() == std::this_thread::get_id())
        {
          waitset_thread_.detach();
        }
        else
        {
          waitset_thread_.join();
        }
      }
    }

    void attach_node_wakeup(
        std::shared_ptr<std::condition_variable> cv,
        std::shared_ptr<std::mutex> mtx,
        std::shared_ptr<std::atomic<bool>> pending_flag)
    {
      stop();
      use_poll_buffer_.store(false, std::memory_order_relaxed);
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        node_wakeup_cv_ = std::move(cv);
        node_wakeup_mutex_ = std::move(mtx);
        node_wakeup_pending_ = std::move(pending_flag);
      }
    }

    void detach_node_wakeup()
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      node_wakeup_cv_.reset();
      node_wakeup_mutex_.reset();
      node_wakeup_pending_.reset();
    }

    void enable_poll_buffer()
    {
      use_poll_buffer_.store(true, std::memory_order_relaxed);
    }

    bool needs_message_info() const
    {
      return use_poll_buffer_.load(std::memory_order_relaxed);
    }

    void push_message(std::shared_ptr<T> msg, const MessageInfo &info)
    {
      // When attached to a node, stop_flag_ is set (the per-subscription thread
      // is not used) but messages are still queued for the node's spin loop.
      if (!msg) return;

      std::shared_ptr<std::condition_variable> ext_cv;
      std::shared_ptr<std::mutex> ext_mtx;
      std::shared_ptr<std::condition_variable> node_cv;
      std::shared_ptr<std::mutex> node_mtx;
      std::shared_ptr<std::atomic<bool>> node_pending;
      // A dropped sample's deleter may re-enter this subscription.
      std::shared_ptr<T> dropped_poll, dropped_dispatch;

      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (use_poll_buffer_.load(std::memory_order_relaxed))
        {
          dropped_poll = pollable_buffer_.push({msg, info}, buffer_bound_);
        }
        if (callback_function_)
        {
          dropped_dispatch = dispatch_queue_.push({std::move(msg), info}, buffer_bound_);
          queued_.store(dispatch_queue_.size(), std::memory_order_release);
        }
        ext_cv = external_notify_cv_;
        ext_mtx = external_notify_mutex_;
        node_cv = node_wakeup_cv_;
        node_mtx = node_wakeup_mutex_;
        node_pending = node_wakeup_pending_;
      }

      if (ext_cv && ext_mtx)
      {
        {
          std::lock_guard<std::mutex> ext_lock(*ext_mtx);
        }
        ext_cv->notify_all();
      }
      if (node_cv && node_mtx)
      {
        {
          std::lock_guard<std::mutex> nlock(*node_mtx);
          if (node_pending)
          {
            node_pending->store(true, std::memory_order_release);
          }
        }
        node_cv->notify_all();
      }
      if (!stop_flag_.load(std::memory_order_acquire)) queue_cv_.notify_one();
    }

    // LWRCL: the callback group (nullptr: the node's default group) and the mutex the callback
    // locks (the group's; none for a Reentrant group). Set before the node dispatches it.
    void set_callback_group(std::shared_ptr<CallbackGroup> group, std::shared_ptr<std::mutex> mutex)
    {
      group_ = std::move(group);
      node_mutex_ = std::move(mutex);
    }

    // Runs the callbacks of all queued messages; returns whether any ran. The callback's mutex is
    // taken before a message is taken from the queue, so callbacks of a MutuallyExclusive group
    // run in arrival order also when several executor threads dispatch.
    template <bool Single = false>
    bool invoke_pending()
    {
      bool did_work = false;
      while (queued_.load(std::memory_order_acquire) != 0)
      {
        std::unique_lock<std::mutex> nlock;
        if (!detail::acquire_callback(group_.get(), node_mutex_, nlock)) break;
        BufferedMessage next;
        {
          std::lock_guard<std::mutex> lock(queue_mutex_);
          if (dispatch_queue_.empty()) break;
          next = dispatch_queue_.pop();
          queued_.store(dispatch_queue_.size(), std::memory_order_release);
        }
        auto &msg = next.message;
        if (msg && callback_function_)
        {
          did_work = true;
          try
          {
            detail::MessageInfoScope scope(next.info);
            callback_function_(std::move(msg));
          }
          catch (const std::exception &e)
          {
            std::cerr << "Exception in subscription callback: " << e.what() << std::endl;
          }
          catch (...)
          {
            std::cerr << "Unknown exception in subscription callback." << std::endl;
          }
          if constexpr (Single) return true;
        }
      }
      return did_work;
    }

    void set_external_notifier(
        std::shared_ptr<std::condition_variable> cv,
        std::shared_ptr<std::mutex> mtx)
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      external_notify_cv_ = std::move(cv);
      external_notify_mutex_ = std::move(mtx);
    }

    void clear_external_notifier()
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      external_notify_cv_.reset();
      external_notify_mutex_.reset();
    }

    bool take(std::shared_ptr<T> &out_msg, MessageInfo &info)
    {
      std::unique_lock<std::mutex> lock(queue_mutex_);
      if (pollable_buffer_.empty()) return false;
      auto front = pollable_buffer_.pop();
      lock.unlock();
      out_msg = std::move(front.message);
      info = front.info;
      return true;
    }

    bool take(T &out_msg, MessageInfo &info)
    {
      std::shared_ptr<T> msg_ptr;
      if (!take(msg_ptr, info) || !msg_ptr) return false;
      out_msg = *msg_ptr;
      return true;
    }

    bool has_message() const
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      return !pollable_buffer_.empty();
    }

    bool take_loaned(LoanedSubscriptionMessage<T> &out_loaned)
    {
      std::shared_ptr<T> msg_ptr;
      MessageInfo info;
      if (!take(msg_ptr, info) || !msg_ptr) return false;
      out_loaned = LoanedSubscriptionMessage<T>(std::move(msg_ptr));
      return true;
    }

  private:
    using MessageQueue = core::MessageQueue<T>;
    using BufferedMessage = typename MessageQueue::BufferedMessage;

    void waitset_loop()
    {
      while (!stop_flag_.load(std::memory_order_acquire))
      {
        BufferedMessage next;
        {
          std::unique_lock<std::mutex> lock(queue_mutex_);
          queue_cv_.wait(lock, [this]() {
            return stop_flag_.load(std::memory_order_acquire) || !dispatch_queue_.empty();
          });
          if (stop_flag_.load(std::memory_order_acquire)) break;
          if (!dispatch_queue_.empty())
          {
            next = dispatch_queue_.pop();
            queued_.store(dispatch_queue_.size(), std::memory_order_release);
          }
        }
        auto &msg = next.message;
        if (msg && callback_function_)
        {
          std::unique_lock<std::mutex> nlock;
          if (node_mutex_)
          {
            nlock = std::unique_lock<std::mutex>(*node_mutex_);
          }
          try
          {
            detail::MessageInfoScope scope(next.info);
            callback_function_(std::move(msg));
          }
          catch (const std::exception &e)
          {
            std::cerr << "Exception in subscription callback: " << e.what() << std::endl;
          }
          catch (...)
          {
            std::cerr << "Unknown exception in subscription callback." << std::endl;
          }
        }
      }
    }

    std::function<void(std::shared_ptr<T>)> callback_function_;
    std::shared_ptr<std::mutex> node_mutex_;
    std::atomic<bool> stop_flag_;
    std::atomic<bool> use_poll_buffer_{true};
    std::thread waitset_thread_;
    mutable std::mutex queue_mutex_;
    std::condition_variable queue_cv_;
    MessageQueue pollable_buffer_;
    MessageQueue dispatch_queue_;
    std::atomic<size_t> queued_{0};  // dispatch_queue_.size(), readable without queue_mutex_
    std::shared_ptr<CallbackGroup> group_;
    size_t buffer_bound_;
    std::shared_ptr<std::condition_variable> external_notify_cv_;
    std::shared_ptr<std::mutex> external_notify_mutex_;
    std::shared_ptr<std::condition_variable> node_wakeup_cv_;
    std::shared_ptr<std::mutex> node_wakeup_mutex_;
    std::shared_ptr<std::atomic<bool>> node_wakeup_pending_;
  };

  class ISubscription
  {
  public:

    using SharedPtr = std::shared_ptr<ISubscription>;
    virtual ~ISubscription() = default;
    virtual void stop() = 0;
    virtual void attach_to_node(
        std::shared_ptr<std::condition_variable> cv,
        std::shared_ptr<std::mutex> mtx,
        std::shared_ptr<std::atomic<bool>> pending_flag) = 0;
    virtual void detach_from_node() = 0;
    // Runs pending callbacks; returns whether any callback ran.
    virtual bool invoke_pending() = 0;
    virtual bool invoke_one() = 0;
  };

  namespace zenoh_compat
  {
    // Topic samples, queries and replies use the same CDR encapsulation.
    // CDR reads 16- and 32-bit values through typed pointers. Zenoh may
    // provide a slice at a non-aligned offset inside a transport frame.
    template<class T>
    std::shared_ptr<T> decode_payload(const zenoh::Bytes &payload)
    {
      auto decode = [](const uint8_t *data, size_t size) -> std::shared_ptr<T> {
        if (size < 4) return {};
        auto message = std::make_shared<T>();
        Serialization<T>::deserialize_from_buffer(data, size, message.get());
        return message;
      };
      auto slices = payload.slice_iter();
      const auto first = slices.next();
      if (!first) return {};
      const bool contiguous = !slices.next();
      if (contiguous && reinterpret_cast<std::uintptr_t>(first->data) % alignof(uint32_t) == 0)
        return decode(first->data, first->len);

      // Keep short CDR frames on the stack. For larger fragmented or
      // misaligned samples let Zenoh collect the bytes into aligned storage.
      alignas(uint32_t) uint8_t local[128];
      const size_t size = contiguous ? first->len : payload.size();
      if (size < 4) return {};
      if (size > sizeof(local))
      {
        const auto buffer = payload.as_vector();
        return decode(buffer.data(), buffer.size());
      }
      if (contiguous) std::memcpy(local, first->data, size);
      else if (payload.reader().read(local, size) != size) return {};
      return decode(local, size);
    }
  } // namespace zenoh_compat

  template <typename T>
  class Subscription : public ISubscription, public std::enable_shared_from_this<Subscription<T>>
  {
  public:
    using SharedPtr = std::shared_ptr<Subscription<T>>;

    Subscription(
        std::shared_ptr<ZenohParticipant> participant,
        const std::string &topic_name,
        const QoS &qos,
        std::function<void(std::shared_ptr<T>)> callback_function,
        std::shared_ptr<std::mutex> node_mutex,
        size_t node_id = 0,
        const std::string &node_namespace = "/",
        const std::string &node_name = "lwrcl_node",
        const zenoh_compat::TopicType *type = nullptr)
        : ISubscription(),
          std::enable_shared_from_this<Subscription<T>>(),
          participant_(std::move(participant)),
          topic_name_(topic_name),
          entity_id_(participant_ ? participant_->next_entity_id() : 0),
          waitset_(std::make_shared<SubscriberWaitSet<T>>(
              std::move(callback_function), std::move(node_mutex), pollable_buffer_bound(qos))),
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

      // Subscribe with a wildcard hash: peers whose hash differs (e.g. a type
      // without generated type information) are still received.
      const std::string sub_key = zenoh_compat::make_topic_sub_keyexpr(
          domain_id, topic_name_, dds_type);

      auto ws = waitset_;
      auto alive = alive_;
      auto on_sample = [ws, alive](const zenoh::Sample &sample) {
        if (!alive->load(std::memory_order_acquire)) return;
        try
        {
          const zenoh::Bytes &payload = sample.get_payload();
          auto msg = zenoh_compat::decode_payload<T>(payload);
          if (!msg) return;

          MessageInfo info;
          info.from_intra_process = false;
#if defined(Z_FEATURE_SHARED_MEMORY) && defined(Z_FEATURE_UNSTABLE_API)
          // A peer on this host wrote the sample into shared memory.
          if (payload.as_shm()) info.delivery_path = DeliveryPath::SharedMemory;
#endif
          info.received_timestamp = std::chrono::system_clock::now();
          info.source_timestamp = info.received_timestamp;
          if (auto att_opt = sample.get_attachment())
          {
            try
            {
              zenoh_compat::AttachmentData att(att_opt->get());
              info.source_timestamp = std::chrono::system_clock::time_point(
                  std::chrono::duration_cast<std::chrono::system_clock::duration>(
                      std::chrono::nanoseconds(att.source_timestamp())));
              info.sequence_number = static_cast<uint64_t>(att.sequence_number());
              std::memcpy(info.publisher_gid, att.source_gid().data(), sizeof(info.publisher_gid));
            }
            catch (...)
            {
            }
          }
          ws->push_message(std::move(msg), info);
        }
        catch (...)
        {
          // Malformed sample: drop it. Exceptions must not reach zenoh-c.
        }
      };

      try
      {
#if defined(Z_FEATURE_UNSTABLE_API)
        if (qos.get_durability() == QoS::DurabilityPolicy::TRANSIENT_LOCAL)
        {
          // Late-joiner delivery: fetch the history cached by TRANSIENT_LOCAL
          // (advanced) publishers, including ones that appear later.
          zenoh::ext::SessionExt::AdvancedSubscriberOptions adv_opts;
          zenoh::ext::SessionExt::AdvancedSubscriberOptions::HistoryOptions history;
          history.detect_late_publishers = true;
          history.max_samples = qos.get_depth();
          adv_opts.history = history;
          adv_sub_.emplace(participant_->session().ext().declare_advanced_subscriber(
              zenoh::KeyExpr(sub_key), std::move(on_sample), zenoh::closures::none, std::move(adv_opts)));
        }
        else
#endif
        {
          sub_.emplace(participant_->session().declare_subscriber(
              zenoh::KeyExpr(sub_key), std::move(on_sample), zenoh::closures::none));
        }

        const std::string lv_key = zenoh_compat::make_liveliness_keyexpr(
            domain_id,
            participant_->zid_str(),
            node_id,
            entity_id_,
            "MS",
            node_namespace,
            node_name,
            topic_name_,
            dds_type,
            type_hash,
            zenoh_compat::qos_to_keyexpr(qos));
        lv_token_.emplace(participant_->session().liveliness_declare_token(
            zenoh::KeyExpr(lv_key)));

        const std::string pub_pattern =
            "@ros2_lv/" + std::to_string(domain_id) + "/*/*/*/MP/*/*/*/" +
            zenoh_compat::mangle_name(zenoh_compat::normalize_fq_name(topic_name_)) + "/**";
        pub_counter_ = std::make_unique<zenoh_compat::LivelinessCounter>(
            participant_->session(), pub_pattern);

        waitset_->start();
      }
      catch (const std::exception &e)
      {
        cleanup();
        throw std::runtime_error("Failed to create Zenoh subscription: " + std::string(e.what()));
      }
    }

    // A subscription of a node on a Native IPC graph (see core/native_graph.hpp): the node's Native
    // dispatch runs its callback, so this object only answers queries.
    Subscription(std::shared_ptr<detail::NativeSubscription<T>> native, const std::string &topic_name)
        : ISubscription(),
          std::enable_shared_from_this<Subscription<T>>(),
          topic_name_(topic_name),
          entity_id_(0),
          alive_(std::make_shared<std::atomic<bool>>(true)),
          native_(std::move(native))
    {
      if (!native_) throw std::invalid_argument("Missing Native subscription");
    }

    ~Subscription() override { cleanup(); }

    Subscription(const Subscription &) = delete;
    Subscription &operator=(const Subscription &) = delete;
    Subscription(Subscription &&) = delete;
    Subscription &operator=(Subscription &&) = delete;

    void stop() override
    {
      if (waitset_) waitset_->stop();
    }

    void attach_to_node(
        std::shared_ptr<std::condition_variable> cv,
        std::shared_ptr<std::mutex> mtx,
        std::shared_ptr<std::atomic<bool>> pending_flag) override
    {
      if (waitset_) waitset_->attach_node_wakeup(std::move(cv), std::move(mtx), std::move(pending_flag));
    }

    void detach_from_node() override
    {
      if (waitset_) waitset_->detach_node_wakeup();
    }

    void enable_poll_buffer()
    {
      if (waitset_) waitset_->enable_poll_buffer();
    }

    // LWRCL: see SubscriberWaitSet::set_callback_group (called by Node before registration).
    void lwrcl_set_callback_group(std::shared_ptr<CallbackGroup> group, std::shared_ptr<std::mutex> mutex)
    {
      if (waitset_) waitset_->set_callback_group(std::move(group), std::move(mutex));
    }

    bool invoke_one() override
    {
      return waitset_ && waitset_->template invoke_pending<true>();
    }

    bool invoke_pending() override
    {
      return waitset_ ? waitset_->invoke_pending() : false;
    }

    int32_t get_publisher_count() const
    {
      if (native_) return native_->publisher_count();
      return pub_counter_ ? pub_counter_->count() : 0;
    }

    std::string get_topic_name() const { return topic_name_; }

    bool take(std::shared_ptr<T> &out_msg, MessageInfo &info)
    {
      if (native_)
      {
        auto msg = std::make_shared<T>();
        if (!native_->take(*msg, info)) return false;
        out_msg = std::move(msg);
        return true;
      }
      return waitset_ ? waitset_->take(out_msg, info) : false;
    }

    bool take(T &out_msg, MessageInfo &info)
    {
      if (native_) return native_->take(out_msg, info);
      return waitset_ ? waitset_->take(out_msg, info) : false;
    }

    bool take(std::shared_ptr<T> &out_msg)
    {
      MessageInfo info;
      return take(out_msg, info);
    }

    bool take(T &out_msg)
    {
      MessageInfo info;
      return take(out_msg, info);
    }

    bool has_message() const
    {
      if (native_) return native_->has_message();
      return waitset_ ? waitset_->has_message() : false;
    }
    bool has_data() const { return has_message(); }

    bool take_loaned_message(LoanedSubscriptionMessage<T> &out_loaned)
    {
      return waitset_ ? waitset_->take_loaned(out_loaned) : false;
    }

    SubscriptionHolder make_waitset_holder()
    {
      if (auto native = native_)
        return SubscriptionHolder{
            this,
            [native]() -> bool { return native->has_message(); },
            [native](void *out, MessageInfo &info) -> bool { return native->take(*static_cast<T *>(out), info); }};
      auto ws = waitset_;
      return SubscriptionHolder{
          this,
          [ws]() -> bool { return ws->has_message(); },
          [ws](void *out, MessageInfo &info) -> bool {
            return ws->take(*static_cast<T *>(out), info);
          }};
    }

    void set_external_notifier(
        std::shared_ptr<std::condition_variable> cv,
        std::shared_ptr<std::mutex> mtx)
    {
      if (waitset_) waitset_->set_external_notifier(std::move(cv), std::move(mtx));
    }

    void clear_external_notifier()
    {
      if (waitset_) waitset_->clear_external_notifier();
    }

  private:
    void cleanup()
    {
      if (!alive_->exchange(false, std::memory_order_acq_rel)) return;
      zenoh_compat::release(pub_counter_);
      zenoh_compat::release(lv_token_);
      zenoh_compat::release(sub_);
#if defined(Z_FEATURE_UNSTABLE_API)
      zenoh_compat::release(adv_sub_);
#endif
      if (waitset_) waitset_->stop();
    }

    std::shared_ptr<ZenohParticipant> participant_;
    std::string topic_name_;
    uint32_t entity_id_;
    std::shared_ptr<SubscriberWaitSet<T>> waitset_;
    std::shared_ptr<std::atomic<bool>> alive_;
    std::optional<zenoh::Subscriber<void>> sub_;
#if defined(Z_FEATURE_UNSTABLE_API)
    std::optional<zenoh::ext::AdvancedSubscriber<void>> adv_sub_;
#endif
    std::optional<zenoh::LivelinessToken> lv_token_;
    std::unique_ptr<zenoh_compat::LivelinessCounter> pub_counter_;
    std::shared_ptr<detail::NativeSubscription<T>> native_;
  };

  class WaitSet
  {
  public:
    WaitSet() = default;

    template <typename T>
    WaitSet(std::initializer_list<std::shared_ptr<Subscription<T>>> init_list)
    {
      for (const auto &sub : init_list) add_subscription<T>(sub);
    }

    template <typename T>
    void add_subscription(std::shared_ptr<Subscription<T>> sub)
    {
      if (!sub) throw std::invalid_argument("Cannot add null subscription to WaitSet");
      sub->enable_poll_buffer();
      SubscriptionHolder holder;
      holder.id = sub.get();
      holder.has_message = [sub]() -> bool { return sub->has_message(); };
      holder.take = [sub](void *data_ptr, MessageInfo &info) -> bool {
        T *typed_ptr = static_cast<T *>(data_ptr);
        return sub->take(*typed_ptr, info);
      };
      subs_.push_back(std::move(holder));
    }

    template <typename T>
    void remove_subscription(const std::shared_ptr<Subscription<T>> &sub)
    {
      if (!sub) return;
      const void *target_id = sub.get();
      subs_.erase(
          std::remove_if(subs_.begin(), subs_.end(),
                         [target_id](const SubscriptionHolder &h) { return h.id == target_id; }),
          subs_.end());
    }

    WaitResult wait() { return wait_for(std::chrono::nanoseconds(-1)); }

    template <typename Rep, typename Period>
    WaitResult wait(std::chrono::duration<Rep, Period> timeout)
    {
      return wait_for(std::chrono::duration_cast<std::chrono::nanoseconds>(timeout));
    }

    WaitResult wait_for(std::chrono::nanoseconds timeout)
    {
      auto start = std::chrono::steady_clock::now();
      while (true)
      {
        for (auto &holder : subs_)
        {
          if (holder.has_message()) return WaitResult(WaitResultKind::Ready);
        }
        if (!ok()) return WaitResult(WaitResultKind::Error);
        if (timeout.count() >= 0)
        {
          if (std::chrono::steady_clock::now() - start >= timeout)
          {
            return WaitResult(WaitResultKind::Timeout);
          }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }

    const std::vector<SubscriptionHolder> &get_subscriptions() const { return subs_; }

  private:
    std::vector<SubscriptionHolder> subs_;
  };
} // namespace lwrcl

#endif // LWRCL_SUBSCRIBER_HPP_
