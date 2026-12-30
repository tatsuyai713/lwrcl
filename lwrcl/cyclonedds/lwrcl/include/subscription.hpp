#ifndef LWRCL_SUBSCRIBER_HPP_
#define LWRCL_SUBSCRIBER_HPP_

#include "core/dds_callback_scope.hpp"
#include "core/message_queue.hpp"
#include "core/polling_wait_set.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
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

    void assign_copy(std::shared_ptr<T> value)
    {
      *this = LoanedSubscriptionMessage(std::move(value));
    }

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
  class SubscriberWaitSet : public std::enable_shared_from_this<SubscriberWaitSet<T>>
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
      waitset_thread_ = std::thread(&SubscriberWaitSet::run, this->shared_from_this());
    }

    void stop(bool handover = false)
    {
      if (!handover) cancelled_.store(true, std::memory_order_release);
      stop_flag_.store(true, std::memory_order_release);
      std::thread worker;
      {
        std::lock_guard<std::mutex> lock(guard_mutex_);
        if (stop_guard_)
        {
          try { stop_guard_->trigger_value(true); }
          catch (...) {}
        }
        worker = std::move(waitset_thread_);
      }
      if (!worker.joinable()) return;
      // The thread keeps this wait set alive until run() has returned.
      if (worker.get_id() == std::this_thread::get_id()) worker.detach();
      else worker.join();
    }

    void release_dds_resources()
    {
      {
        std::unique_lock<std::mutex> lock(buffer_mutex_);
        auto released = std::exchange(pollable_buffer_, {});
        buffered_size_.store(0, std::memory_order_relaxed);
        lock.unlock();  // Destroy queued messages outside the buffer lock.
      }
      std::lock_guard<std::mutex> take_lock(take_mutex_);
      read_cond_.reset();
      reader_.reset();
    }

    bool is_stopped() const { return cancelled_.load(std::memory_order_acquire); }

    void add_to_waitset(dds::core::cond::WaitSet &ws)
    {
      stop(true);
      if (is_stopped()) return;
      if (callback_function_) use_poll_buffer_.store(false, std::memory_order_relaxed);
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
      if (!is_stopped() && read_cond_ && read_cond_->trigger_value())
      {
        return take_available();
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
      if (!has_message()) return false;
      std::unique_lock<std::mutex> lock(buffer_mutex_);
      if (pollable_buffer_.empty())
      {
        return false;
      }
      auto message = pollable_buffer_.pop(info);
      buffered_size_.store(pollable_buffer_.size(), std::memory_order_relaxed);
      lock.unlock();  // Replacing out_msg can run a user deleter.
      out_msg = std::move(message);
      return true;
    }

    bool take(T &out_msg, lwrcl::MessageInfo &info)
    {
      std::shared_ptr<T> msg_ptr;
      if (!take(msg_ptr, info) || !msg_ptr)
      {
        return false;
      }
      // The poll queue owns a separate, non-loaned sample.
      if constexpr (std::is_nothrow_move_assignable_v<T>)
        out_msg = std::move(*msg_ptr);
      else
        out_msg = *msg_ptr;
      return true;
    }

    bool has_message() const
    {
      return buffered_count() != 0;
    }

    size_t buffered_count() const
    {
      return buffered_size_.load(std::memory_order_relaxed);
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
    bool take_available()
    {
      // spin_some and the background reader must dispatch batches in take order.
      // A recursive spin_some from a callback should simply skip this reader.
      if (node_mutex_ && detail::DdsCallbackScope::holds(node_mutex_.get())) return false;
      if (dispatching_.test_and_set(std::memory_order_acquire)) return false;
      struct ResetDispatch
      {
        std::atomic_flag &flag;
        ~ResetDispatch() { flag.clear(std::memory_order_release); }
      } reset{dispatching_};
      std::unique_lock<std::mutex> take_lock(take_mutex_);
      if (!reader_ || cancelled_.load()) return false;
      try
      {
        dds::sub::LoanedSamples<T> samples = reader_->take();
        take_lock.unlock();  // A callback may itself request a DDS loan.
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
                // A mutable callback can run concurrently with take().
                auto queued = callback_function_ ? std::make_shared<T>(*message_copy) : std::move(message_copy);
                std::shared_ptr<T> evicted;
                {
                  std::lock_guard<std::mutex> lock(buffer_mutex_);
                  evicted = pollable_buffer_.push(std::move(queued), new_info, buffer_bound_);
                  buffered_size_.store(pollable_buffer_.size(), std::memory_order_relaxed);
                }
              }
              if (callback_function_)
              {
                std::unique_lock<std::mutex> lock;
                if (node_mutex_)
                {
                  lock = std::unique_lock<std::mutex>(*node_mutex_, std::defer_lock);
                  // A callback holding this mutex may be stopping our worker.
                  while (!lock.try_lock())
                  {
                    if (cancelled_.load()) return false;
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                  }
                }
                if (cancelled_.load()) return false;
                try
                {
                  detail::DdsCallbackScope scope(node_mutex_.get());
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
          return true;
        }
      }
      catch (const dds::core::Exception &e)
      {
        std::cerr << "DDS Exception in take_available: " << e.what() << std::endl;
      }
      return false;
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
    std::atomic<bool> cancelled_{false};
    std::thread waitset_thread_;
    std::mutex buffer_mutex_;
    // Pollers only need a size snapshot. Publish it under buffer_mutex_;
    // accessing the queue itself still requires the lock.
    std::atomic<size_t> buffered_size_{0};
    std::atomic_flag dispatching_ = ATOMIC_FLAG_INIT;
    std::mutex take_mutex_;
    core::MessageQueue<T> pollable_buffer_;
    size_t buffer_bound_;
    std::atomic<bool> use_poll_buffer_{true};
    mutable std::atomic<int32_t> count_{0};
  };

  class ISubscription
  {
  public:

    using SharedPtr = std::shared_ptr<ISubscription>;
    virtual ~ISubscription() = default;
    virtual void stop() = 0;
    virtual bool is_stopped() const { return false; }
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
      return waitset_->get_publisher_count();
    }

    void stop() override { waitset_->stop(); }
    bool is_stopped() const override { return waitset_->is_stopped(); }

    void add_to_waitset(dds::core::cond::WaitSet &ws) override
    {
      waitset_->add_to_waitset(ws);
    }

    void detach_from_waitset(dds::core::cond::WaitSet &ws) override
    {
      waitset_->detach_from_waitset(ws);
    }

    bool invoke_if_data() override
    {
      return waitset_->invoke_if_data();
    }

    bool take(std::shared_ptr<T> &out_msg, lwrcl::MessageInfo &info) { return waitset_->take(out_msg, info); }
    bool take(T &out_msg, lwrcl::MessageInfo &info) { return waitset_->take(out_msg, info); }

    bool take(std::shared_ptr<T> &out_msg)
    {
      lwrcl::MessageInfo info;
      return waitset_->take(out_msg, info);
    }

    bool take(T &out_msg)
    {
      lwrcl::MessageInfo info;
      return waitset_->take(out_msg, info);
    }

    bool has_message() const { return waitset_->has_message(); }
    bool has_data() const { return has_message(); }

    bool take_loaned_message(LoanedSubscriptionMessage<T> &out_loaned)
    {
      return waitset_->take_loaned(out_loaned);
    }

    bool can_loan_messages() const { return reader_ != nullptr; }

    dds::sub::DataReader<T> *get_reader() const { return reader_.get(); }

    size_t get_message_count() const { return waitset_->buffered_count(); }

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
          waitset_(std::make_shared<SubscriberWaitSet<T>>(
              std::move(callback_function), std::move(node_mutex), pollable_buffer_bound(qos))),
          topic_(nullptr),
          subscriber_(nullptr),
          reader_(nullptr),
          topic_owned_(false)
    {
      ::lwrcl::detail::validate_dds_durations(qos, false);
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
          reader_qos << dds::core::policy::History::KeepLast(::lwrcl::detail::dds_history_depth(qos));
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
        waitset_->ready(reader_);
        waitset_->start();
      }
      catch (const dds::core::Exception &e)
      {
        cleanup();
        throw std::runtime_error("Failed to create subscription: " + std::string(e.what()));
      }
    }

    void cleanup()
    {
      // Self-shutdown defers DDS cleanup until the callback returns.
      waitset_->stop();
      waitset_.reset();
      reader_.reset();
      subscriber_.reset();
      if (topic_ && topic_owned_)
      {
        topic_.reset();
      }
    }

    std::shared_ptr<dds::domain::DomainParticipant> participant_owner_;
    dds::domain::DomainParticipant *participant_;
    std::shared_ptr<SubscriberWaitSet<T>> waitset_;
    std::shared_ptr<dds::topic::Topic<T>> topic_;
    std::shared_ptr<dds::sub::Subscriber> subscriber_;
    std::shared_ptr<dds::sub::DataReader<T>> reader_;
    bool topic_owned_;
  };

  class WaitSet : public core::PollingWaitSet<Subscription, SubscriptionHolder, ok>
  {
  public:
    using PollingWaitSet::PollingWaitSet;
  };
} // namespace lwrcl

#endif // LWRCL_SUBSCRIBER_HPP_
