#ifndef LWRCL_SUBSCRIBER_HPP_
#define LWRCL_SUBSCRIBER_HPP_

#include <algorithm>
#include <atomic>
#include <chrono>
#include <deque>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <dds/core/cond/WaitSet.hpp>
#include <dds/dds.hpp>
#include <dds/sub/cond/ReadCondition.hpp>
#include "qos.hpp"

#define MAX_POLLABLE_BUFFER_SIZE 100

namespace lwrcl
{
  bool ok(void);

  template <typename T>
  class LoanedSubscriptionMessage
  {
  public:
    struct SampleInfo
    {
      bool valid_data = false;
    };

    LoanedSubscriptionMessage() = default;

    LoanedSubscriptionMessage(
        std::shared_ptr<dds::sub::LoanedSamples<T>> samples,
        const T *data_ptr)
        : samples_(std::move(samples)),
          data_ptr_(data_ptr),
          is_valid_(data_ptr_ != nullptr)
    {
    }

    explicit LoanedSubscriptionMessage(std::shared_ptr<T> shared_message)
        : shared_message_(std::move(shared_message)),
          data_ptr_(shared_message_.get()),
          is_valid_(data_ptr_ != nullptr)
    {
    }

    ~LoanedSubscriptionMessage() = default;

    LoanedSubscriptionMessage(const LoanedSubscriptionMessage &) = delete;
    LoanedSubscriptionMessage &operator=(const LoanedSubscriptionMessage &) = delete;

    LoanedSubscriptionMessage(LoanedSubscriptionMessage &&other) noexcept
        : samples_(std::move(other.samples_)),
          shared_message_(std::move(other.shared_message_)),
          data_ptr_(other.data_ptr_),
          is_valid_(other.is_valid_)
    {
      other.data_ptr_ = nullptr;
      other.is_valid_ = false;
    }

    LoanedSubscriptionMessage &operator=(LoanedSubscriptionMessage &&other) noexcept
    {
      if (this != &other)
      {
        samples_ = std::move(other.samples_);
        shared_message_ = std::move(other.shared_message_);
        data_ptr_ = other.data_ptr_;
        is_valid_ = other.is_valid_;
        other.data_ptr_ = nullptr;
        other.is_valid_ = false;
      }
      return *this;
    }

    bool is_valid() const { return is_valid_; }
    explicit operator bool() const { return is_valid_; }

    T &get()
    {
      if (!is_valid_ || data_ptr_ == nullptr)
        throw std::runtime_error("Attempting to access invalid loaned message");
      return const_cast<T &>(*data_ptr_);
    }

    const T &get() const
    {
      if (!is_valid_ || data_ptr_ == nullptr)
        throw std::runtime_error("Attempting to access invalid loaned message");
      return *data_ptr_;
    }

    T *operator->() { return &get(); }
    const T *operator->() const { return &get(); }
    T &operator*() { return get(); }
    const T &operator*() const { return get(); }

    SampleInfo get_sample_info() const
    {
      if (!is_valid_)
        throw std::runtime_error("Attempting to access sample info of invalid loaned message");
      return SampleInfo{true};
    }

    void release()
    {
      samples_.reset();
      shared_message_.reset();
      data_ptr_ = nullptr;
      is_valid_ = false;
    }

  private:
    std::shared_ptr<dds::sub::LoanedSamples<T>> samples_;
    std::shared_ptr<T> shared_message_;
    const T *data_ptr_ = nullptr;
    bool is_valid_ = false;
  };

  struct MessageInfo
  {
    std::chrono::system_clock::time_point source_timestamp;
    bool from_intra_process = false;
  };

  enum class WaitResultKind
  {
    Ready,
    Timeout,
    Error
  };

  class WaitResult
  {
  public:
    explicit WaitResult(WaitResultKind k) : kind_(k) {}
    WaitResultKind kind() const { return kind_; }

  private:
    WaitResultKind kind_;
  };

  struct SubscriptionHolder
  {
    const void *id = nullptr;
    std::function<bool()> has_message;
    std::function<bool(void *, MessageInfo &)> take;
  };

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
          reader_(nullptr),
          stop_flag_(false),
          waitset_thread_(),
          lwrcl_subscriber_mutex_(std::make_shared<std::mutex>()),
          pollable_buffer_(),
          buffer_bound_(buffer_bound > 0 ? buffer_bound : 1),
          count_(0)
    {
    }

    ~SubscriberWaitSet()
    {
      stop();
      release_dds_resources();
    }

    SubscriberWaitSet(const SubscriberWaitSet &) = delete;
    SubscriberWaitSet &operator=(const SubscriberWaitSet &) = delete;
    SubscriberWaitSet(SubscriberWaitSet &&) = delete;
    SubscriberWaitSet &operator=(SubscriberWaitSet &&) = delete;

    void ready(std::shared_ptr<dds::sub::DataReader<T>> reader)
    {
      reader_ = std::move(reader);
      stop_flag_.store(false, std::memory_order_release);
      read_cond_ = std::make_shared<dds::sub::cond::ReadCondition>(
          *reader_, dds::sub::status::DataState::any_data());
    }

    void start()
    {
      stop_flag_.store(false, std::memory_order_release);
      waitset_thread_ = std::thread(&SubscriberWaitSet::run, this);
    }

    void stop()
    {
      stop_flag_.store(true, std::memory_order_release);
      {
        std::lock_guard<std::mutex> lock(guard_mutex_);
        if (stop_guard_)
        {
          try { stop_guard_->trigger_value(true); }
          catch (...) {}
        }
      }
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

    // Must be called BEFORE resetting subscriber_ and topic_ in Subscription::cleanup().
    void release_dds_resources()
    {
      {
        std::lock_guard<std::mutex> lock(*lwrcl_subscriber_mutex_);
        pollable_buffer_.clear();
      }
      std::lock_guard<std::mutex> take_lock(take_mutex_);
      read_cond_.reset();
      reader_.reset();
    }

    void add_to_waitset(dds::core::cond::WaitSet &ws)
    {
      stop();
      use_poll_buffer_.store(false, std::memory_order_relaxed);
      if (read_cond_) ws += *read_cond_;
    }

    void detach_from_waitset(dds::core::cond::WaitSet &ws)
    {
      if (read_cond_)
      {
        try { ws -= *read_cond_; }
        catch (...) {}
      }
    }

    bool invoke_if_data()
    {
      if (read_cond_ && read_cond_->trigger_value())
      {
        take_available();
        return true;
      }
      return false;
    }

    int32_t get_publisher_count() const
    {
      if (reader_)
      {
        try
        {
          auto status = reader_->subscription_matched_status();
          count_.store(status.current_count(), std::memory_order_relaxed);
          return status.current_count();
        }
        catch (...)
        {
        }
      }
      return count_.load(std::memory_order_relaxed);
    }

    bool take(std::shared_ptr<T> &out_msg, lwrcl::MessageInfo &info)
    {
      std::lock_guard<std::mutex> lock(*lwrcl_subscriber_mutex_);
      if (pollable_buffer_.empty())
      {
        return false;
      }
      auto front = std::move(pollable_buffer_.front());
      pollable_buffer_.pop_front();
      out_msg = std::move(front.first);
      info = front.second;
      return true;
    }

    bool take(T &out_msg, lwrcl::MessageInfo &info)
    {
      std::shared_ptr<T> msg_ptr;
      if (!take(msg_ptr, info) || !msg_ptr)
      {
        return false;
      }
      // Copy instead of std::move so read-only DDS/SHM loaned samples and callback shared_ptrs are never corrupted.
      out_msg = *msg_ptr;
      return true;
    }

    bool has_message() const
    {
      std::lock_guard<std::mutex> lock(*lwrcl_subscriber_mutex_);
      return !pollable_buffer_.empty();
    }

    size_t buffered_count() const
    {
      std::lock_guard<std::mutex> lock(*lwrcl_subscriber_mutex_);
      return pollable_buffer_.size();
    }

    bool take_loaned(LoanedSubscriptionMessage<T> &out_loaned)
    {
      std::lock_guard<std::mutex> take_lock(take_mutex_);
      if (!reader_)
      {
        return false;
      }

      try
      {
        // Take at most 1 sample so remaining samples stay in the DataReader queue instead of being dropped.
        dds::sub::LoanedSamples<T> samples = reader_->select().max_samples(1).take();
        if (samples.length() > 0)
        {
          auto loan_guard = std::make_shared<dds::sub::LoanedSamples<T>>(std::move(samples));
          for (auto &s : *loan_guard)
          {
            if (s.info().valid())
            {
              const T *data_ptr = &s.data();
              out_loaned = LoanedSubscriptionMessage<T>(loan_guard, data_ptr);
              return true;
            }
          }
        }
      }
      catch (const dds::core::Exception &)
      {
      }
      return false;
    }

    dds::sub::DataReader<T> *get_reader() const { return reader_.get(); }

  private:
    void take_available()
    {
      std::lock_guard<std::mutex> take_lock(take_mutex_);
      if (!reader_) return;
      try
      {
        dds::sub::LoanedSamples<T> samples = reader_->take();
        if (samples.length() > 0)
        {
          const bool buffer_for_poll = use_poll_buffer_.load(std::memory_order_relaxed);
          for (auto &sample : samples)
          {
            if (sample.info().valid())
            {
              // Own a safe copy in shared_ptr<T> so user code retaining it past Subscription/Node
              // destruction cannot return DDS/SHM loans to a destroyed DataReader.
              auto message_copy = std::make_shared<T>(sample.data());
              if (buffer_for_poll)
              {
                lwrcl::MessageInfo new_info;
                const auto &ts = sample.info().timestamp();
                new_info.source_timestamp = std::chrono::system_clock::time_point(
                    std::chrono::duration_cast<std::chrono::system_clock::duration>(
                        std::chrono::seconds(ts.sec()) + std::chrono::nanoseconds(ts.nanosec())));
                new_info.from_intra_process = false;
                {
                  std::lock_guard<std::mutex> lock(*lwrcl_subscriber_mutex_);
                  pollable_buffer_.emplace_back(message_copy, new_info);
                  if (pollable_buffer_.size() > buffer_bound_)
                  {
                    pollable_buffer_.pop_front();
                  }
                }
              }
              if (callback_function_)
              {
                std::unique_lock<std::mutex> lock;
                if (node_mutex_)
                {
                  lock = std::unique_lock<std::mutex>(*node_mutex_);
                }
                try
                {
                  callback_function_(message_copy);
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
        }
      }
      catch (const dds::core::Exception &e)
      {
        std::cerr << "DDS Exception in take_available: " << e.what() << std::endl;
      }
    }

    void run()
    {
      while (!reader_ && !stop_flag_.load(std::memory_order_acquire))
      {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      if (stop_flag_.load(std::memory_order_acquire)) return;

      try
      {
        dds::sub::cond::ReadCondition read_cond(
            *reader_, dds::sub::status::DataState::any_data());
        dds::core::cond::GuardCondition local_stop_guard;
        dds::core::cond::WaitSet waitset;
        waitset += read_cond;
        waitset += local_stop_guard;
        {
          std::lock_guard<std::mutex> lock(guard_mutex_);
          stop_guard_ = &local_stop_guard;
          if (stop_flag_.load(std::memory_order_acquire))
          {
            local_stop_guard.trigger_value(true);
          }
        }

        auto detach_guard = [&]() {
          {
            std::lock_guard<std::mutex> lock(guard_mutex_);
            stop_guard_ = nullptr;
          }
          try { waitset -= local_stop_guard; } catch (...) {}
          try { waitset -= read_cond; } catch (...) {}
        };

        // get_publisher_count() queries the reader directly, so the matched
        // status is not polled here on every wakeup.
        while (!stop_flag_.load(std::memory_order_acquire))
        {
          try
          {
            waitset.wait(dds::core::Duration::from_millisecs(100));
            if (stop_flag_.load(std::memory_order_acquire)) break;
            if (read_cond.trigger_value())
            {
              take_available();
            }
          }
          catch (const dds::core::TimeoutError &)
          {
          }
          catch (const dds::core::Exception &e)
          {
            if (stop_flag_.load(std::memory_order_acquire)) break;
            std::cerr << "DDS Exception in waitset: " << e.what() << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
          }
        }
        detach_guard();
      }
      catch (const dds::core::Exception &e)
      {
        std::cerr << "Failed to initialize waitset: " << e.what() << std::endl;
      }
    }

    std::function<void(std::shared_ptr<T>)> callback_function_;
    std::shared_ptr<std::mutex> node_mutex_;
    std::shared_ptr<dds::sub::DataReader<T>> reader_;
    std::shared_ptr<dds::sub::cond::ReadCondition> read_cond_;
    std::atomic<bool> stop_flag_;
    std::mutex guard_mutex_;
    dds::core::cond::GuardCondition *stop_guard_{nullptr};
    std::thread waitset_thread_;
    std::shared_ptr<std::mutex> lwrcl_subscriber_mutex_;
    std::mutex take_mutex_;
    std::deque<std::pair<std::shared_ptr<T>, lwrcl::MessageInfo>> pollable_buffer_;
    size_t buffer_bound_;
    std::atomic<bool> use_poll_buffer_{true};
    mutable std::atomic<int32_t> count_{0};
  };

  class ISubscription
  {
  public:
    virtual ~ISubscription() = default;
    virtual void stop() = 0;
    virtual void add_to_waitset(dds::core::cond::WaitSet &ws) = 0;
    virtual void detach_from_waitset(dds::core::cond::WaitSet &ws) = 0;
    virtual bool invoke_if_data() = 0;

  protected:
    ISubscription() = default;
  };

  template <typename T>
  class Subscription : public ISubscription, public std::enable_shared_from_this<Subscription<T>>
  {
  public:
    using SharedPtr = std::shared_ptr<Subscription<T>>;

    Subscription(
        std::shared_ptr<dds::domain::DomainParticipant> participant_owner,
        const std::string &topic_name,
        const QoS &qos,
        std::function<void(std::shared_ptr<T>)> callback_function,
        std::shared_ptr<std::mutex> node_mutex)
        : Subscription(
              participant_owner.get(), topic_name, qos, std::move(callback_function),
              std::move(node_mutex), participant_owner)
    {
    }

    Subscription(
        dds::domain::DomainParticipant *participant,
        const std::string &topic_name,
        const QoS &qos,
        std::function<void(std::shared_ptr<T>)> callback_function,
        std::shared_ptr<std::mutex> node_mutex)
        : Subscription(
              participant, topic_name, qos, std::move(callback_function),
              std::move(node_mutex), nullptr)
    {
    }

    ~Subscription() override
    {
      cleanup();
    }

    Subscription(const Subscription &) = delete;
    Subscription &operator=(const Subscription &) = delete;
    Subscription(Subscription &&) = delete;
    Subscription &operator=(Subscription &&) = delete;

    int32_t get_publisher_count() const
    {
      return waitset_.get_publisher_count();
    }

    void stop() override { waitset_.stop(); }

    void add_to_waitset(dds::core::cond::WaitSet &ws) override
    {
      waitset_.add_to_waitset(ws);
    }

    void detach_from_waitset(dds::core::cond::WaitSet &ws) override
    {
      waitset_.detach_from_waitset(ws);
    }

    bool invoke_if_data() override
    {
      return waitset_.invoke_if_data();
    }

    bool take(std::shared_ptr<T> &out_msg, lwrcl::MessageInfo &info) { return waitset_.take(out_msg, info); }
    bool take(T &out_msg, lwrcl::MessageInfo &info) { return waitset_.take(out_msg, info); }

    bool take(std::shared_ptr<T> &out_msg)
    {
      lwrcl::MessageInfo info;
      return waitset_.take(out_msg, info);
    }

    bool take(T &out_msg)
    {
      lwrcl::MessageInfo info;
      return waitset_.take(out_msg, info);
    }

    bool has_message() const { return waitset_.has_message(); }
    bool has_data() const { return has_message(); }

    bool take_loaned_message(LoanedSubscriptionMessage<T> &out_loaned)
    {
      return waitset_.take_loaned(out_loaned);
    }

    bool can_loan_messages() const { return reader_ != nullptr; }

    dds::sub::DataReader<T> *get_reader() const { return reader_.get(); }

    size_t get_message_count() const { return waitset_.buffered_count(); }

    std::string get_topic_name() const
    {
      if (topic_)
      {
        return topic_->name();
      }
      return "";
    }

  private:
    Subscription(
        dds::domain::DomainParticipant *participant,
        const std::string &topic_name,
        const QoS &qos,
        std::function<void(std::shared_ptr<T>)> callback_function,
        std::shared_ptr<std::mutex> node_mutex,
        std::shared_ptr<dds::domain::DomainParticipant> participant_owner)
        : participant_owner_(std::move(participant_owner)),
          participant_(participant),
          waitset_(std::move(callback_function), std::move(node_mutex), pollable_buffer_bound(qos)),
          topic_(nullptr),
          subscriber_(nullptr),
          reader_(nullptr),
          topic_owned_(false)
    {
      if (participant_ == nullptr)
      {
        throw std::invalid_argument("DomainParticipant pointer must not be null");
      }

      try
      {
        subscriber_ = std::make_shared<dds::sub::Subscriber>(*participant_);
        dds::topic::qos::TopicQos topic_qos;
        topic_ = std::make_shared<dds::topic::Topic<T>>(*participant_, topic_name, topic_qos);
        topic_owned_ = true;

        dds::sub::qos::DataReaderQos reader_qos;
        if (qos.get_history() == QoS::HistoryPolicy::KEEP_ALL)
        {
          reader_qos << dds::core::policy::History::KeepAll();
        }
        else
        {
          reader_qos << dds::core::policy::History::KeepLast(static_cast<int32_t>(qos.get_depth()));
        }

        if (qos.get_reliability() == QoS::ReliabilityPolicy::BEST_EFFORT)
        {
          reader_qos << dds::core::policy::Reliability::BestEffort();
        }
        else
        {
          reader_qos << dds::core::policy::Reliability::Reliable();
        }

        if (qos.get_durability() == QoS::DurabilityPolicy::VOLATILE)
        {
          reader_qos << dds::core::policy::Durability::Volatile();
        }
        else
        {
          reader_qos << dds::core::policy::Durability::TransientLocal();
          // The iceoryx PSMX does not keep history for late-joining readers,
          // so transient-local data (e.g. /tf_static) goes over the network.
          reader_qos << dds::core::policy::PSMXInstances(dds::core::StringSeq{});
        }

        const auto deadline = qos.get_deadline();
        if (!deadline.is_infinite())
        {
          reader_qos << dds::core::policy::Deadline(
              dds::core::Duration(static_cast<int32_t>(deadline.sec), deadline.nsec));
        }

        const auto lease = qos.get_liveliness_lease_duration();
        const dds::core::Duration lease_dur =
            lease.is_infinite()
                ? dds::core::Duration::infinite()
                : dds::core::Duration(static_cast<int32_t>(lease.sec), lease.nsec);
        if (qos.get_liveliness() == QoS::LivelinessPolicy::MANUAL_BY_TOPIC)
        {
          reader_qos << dds::core::policy::Liveliness::ManualByTopic(lease_dur);
        }
        else
        {
          reader_qos << dds::core::policy::Liveliness::Automatic(lease_dur);
        }

        reader_ = std::make_shared<dds::sub::DataReader<T>>(*subscriber_, *topic_, reader_qos);
        waitset_.ready(reader_);
        waitset_.start();
      }
      catch (const dds::core::Exception &e)
      {
        cleanup();
        throw std::runtime_error("Failed to create subscription: " + std::string(e.what()));
      }
    }

    void cleanup()
    {
      // Stop thread and release ReadCondition / DataReader / LoanedSamples BEFORE resetting subscriber/topic.
      waitset_.stop();
      waitset_.release_dds_resources();
      reader_.reset();
      subscriber_.reset();
      if (topic_ && topic_owned_)
      {
        topic_.reset();
      }
    }

    std::shared_ptr<dds::domain::DomainParticipant> participant_owner_;
    dds::domain::DomainParticipant *participant_;
    SubscriberWaitSet<T> waitset_;
    std::shared_ptr<dds::topic::Topic<T>> topic_;
    std::shared_ptr<dds::sub::Subscriber> subscriber_;
    std::shared_ptr<dds::sub::DataReader<T>> reader_;
    bool topic_owned_;
  };

  class WaitSet
  {
  public:
    WaitSet() = default;

    template <typename T>
    WaitSet(std::initializer_list<std::shared_ptr<Subscription<T>>> init_list)
    {
      for (const auto &sub : init_list)
      {
        add_subscription<T>(sub);
      }
    }

    template <typename T>
    void add_subscription(std::shared_ptr<Subscription<T>> sub)
    {
      if (!sub)
      {
        throw std::invalid_argument("Cannot add null subscription to WaitSet");
      }
      SubscriptionHolder holder;
      holder.id = sub.get();
      holder.has_message = [sub]() -> bool
      { return sub->has_message(); };
      holder.take = [sub](void *data_ptr, MessageInfo &info) -> bool
      {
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
      auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(timeout);
      return wait_for(ns);
    }

    WaitResult wait_for(std::chrono::nanoseconds timeout)
    {
      auto start = std::chrono::steady_clock::now();
      while (true)
      {
        for (auto &holder : subs_)
        {
          if (holder.has_message())
          {
            return WaitResult(WaitResultKind::Ready);
          }
        }

        if (!ok())
        {
          return WaitResult(WaitResultKind::Error);
        }

        if (timeout.count() >= 0)
        {
          auto now = std::chrono::steady_clock::now();
          if (now - start >= timeout)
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
