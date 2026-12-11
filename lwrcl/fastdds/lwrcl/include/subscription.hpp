#ifndef LWRCL_SUBSCRIBER_HPP_
#define LWRCL_SUBSCRIBER_HPP_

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

#include "fast_dds_header.hpp"
#include "qos.hpp"

#define MAX_POLLABLE_BUFFER_SIZE 100

namespace lwrcl
{
  template <typename T>
  class Subscription;

  template <typename T>
  class LoanedSubscriptionMessage
  {
  public:
    LoanedSubscriptionMessage() = default;

    LoanedSubscriptionMessage(
        std::shared_ptr<T> shared_message,
        std::shared_ptr<eprosima::fastdds::dds::SampleInfo> shared_info)
        : reader_(nullptr),
          shared_message_(std::move(shared_message)),
          shared_info_(std::move(shared_info)),
          is_valid_(shared_message_ != nullptr)
    {
    }

    ~LoanedSubscriptionMessage()
    {
      release();
    }

    LoanedSubscriptionMessage(const LoanedSubscriptionMessage &) = delete;
    LoanedSubscriptionMessage &operator=(const LoanedSubscriptionMessage &) = delete;
    LoanedSubscriptionMessage(LoanedSubscriptionMessage &&) = delete;
    LoanedSubscriptionMessage &operator=(LoanedSubscriptionMessage &&) = delete;

    bool take_from(
        eprosima::fastdds::dds::DataReader *reader,
        std::weak_ptr<void> reader_owner = {})
    {
      release();
      if (reader == nullptr)
      {
        return false;
      }

      dds::ReturnCode_t ret = reader->take(
          data_seq_,
          info_seq_,
          1,
          eprosima::fastdds::dds::ANY_SAMPLE_STATE,
          eprosima::fastdds::dds::ANY_VIEW_STATE,
          eprosima::fastdds::dds::ANY_INSTANCE_STATE);
      if (ret != dds::RETCODE_OK)
      {
        return false;
      }

      if (data_seq_.length() > 0 && info_seq_.length() > 0 && info_seq_[0].valid_data)
      {
        reader_ = reader;
        reader_owner_ = std::move(reader_owner);
        has_owner_guard_ = !reader_owner_.expired();
        is_valid_ = true;
        return true;
      }

      reader->return_loan(data_seq_, info_seq_);
      return false;
    }

    bool is_valid() const { return is_valid_; }
    explicit operator bool() const { return is_valid_; }

    T &get()
    {
      if (!is_valid_)
      {
        throw std::runtime_error("Attempting to access invalid loaned message");
      }
      if (shared_message_)
      {
        return *shared_message_;
      }
      return data_seq_[0];
    }

    const T &get() const
    {
      if (!is_valid_)
      {
        throw std::runtime_error("Attempting to access invalid loaned message");
      }
      if (shared_message_)
      {
        return *shared_message_;
      }
      return data_seq_[0];
    }

    T *operator->() { return &get(); }
    const T *operator->() const { return &get(); }

    T &operator*() { return get(); }
    const T &operator*() const { return get(); }

    const eprosima::fastdds::dds::SampleInfo &get_sample_info() const
    {
      if (!is_valid_)
      {
        throw std::runtime_error("Attempting to access sample info of invalid loaned message");
      }
      if (shared_info_)
      {
        return *shared_info_;
      }
      return info_seq_[0];
    }

    void release()
    {
      if (is_valid_ && reader_ != nullptr)
      {
        // Only return loan if the owning Subscription is still alive (when tracked).
        std::shared_ptr<void> keep_alive = has_owner_guard_ ? reader_owner_.lock() : nullptr;
        if (!has_owner_guard_ || keep_alive != nullptr)
        {
          dds::ReturnCode_t ret = reader_->return_loan(data_seq_, info_seq_);
          if (ret != dds::RETCODE_OK)
          {
            std::cerr << "Warning: Failed to return loan to DataReader" << std::endl;
          }
        }
      }
      reader_ = nullptr;
      reader_owner_.reset();
      has_owner_guard_ = false;
      shared_message_.reset();
      shared_info_.reset();
      is_valid_ = false;
    }

  private:
    eprosima::fastdds::dds::DataReader *reader_ = nullptr;
    std::weak_ptr<void> reader_owner_;
    bool has_owner_guard_ = false;
    eprosima::fastdds::dds::LoanableSequence<T> data_seq_;
    eprosima::fastdds::dds::SampleInfoSeq info_seq_;
    std::shared_ptr<T> shared_message_;
    std::shared_ptr<eprosima::fastdds::dds::SampleInfo> shared_info_;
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
          wait_set_(),
          terminate_condition_(),
          status_cond_(nullptr),
          message_ptr_(std::make_shared<T>()),
          lwrcl_subscriber_mutex_(std::make_shared<std::mutex>()),
          pollable_buffer_(),
          buffer_bound_(buffer_bound > 0 ? buffer_bound : 1),
          count_(0)
    {
    }

    ~SubscriberWaitSet()
    {
      stop();
      detach();
    }

    SubscriberWaitSet(const SubscriberWaitSet &) = delete;
    SubscriberWaitSet &operator=(const SubscriberWaitSet &) = delete;
    SubscriberWaitSet(SubscriberWaitSet &&) = delete;
    SubscriberWaitSet &operator=(SubscriberWaitSet &&) = delete;

    void ready(eprosima::fastdds::dds::DataReader *reader)
    {
      reader_ = reader;
      stop_flag_.store(false, std::memory_order_release);

      status_cond_ = &reader_->get_statuscondition();

      eprosima::fastdds::dds::StatusMask status_mask =
          eprosima::fastdds::dds::StatusMask::data_available();
      status_mask |= eprosima::fastdds::dds::StatusMask::subscription_matched();
      status_cond_->set_enabled_statuses(status_mask);

      wait_set_.attach_condition(*status_cond_);
      wait_set_.attach_condition(terminate_condition_);
      conditions_attached_ = true;
    }

    void start()
    {
      stop_flag_.store(false, std::memory_order_release);
      terminate_condition_.set_trigger_value(false);
      waitset_thread_ = std::thread(&SubscriberWaitSet::run, this);
    }

    void stop()
    {
      stop_flag_.store(true, std::memory_order_release);
      terminate_condition_.set_trigger_value(true);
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

    // Must be called BEFORE deleting reader_ so WaitSet does not hold a dangling StatusCondition*.
    void detach()
    {
      if (conditions_attached_)
      {
        if (status_cond_ != nullptr)
        {
          (void)wait_set_.detach_condition(*status_cond_);
        }
        (void)wait_set_.detach_condition(terminate_condition_);
        conditions_attached_ = false;
      }
      status_cond_ = nullptr;
      reader_ = nullptr;
    }

    void add_to_waitset(eprosima::fastdds::dds::WaitSet &ws)
    {
      stop();
      use_poll_buffer_.store(false, std::memory_order_relaxed);
      if (status_cond_ != nullptr)
      {
        ws.attach_condition(*status_cond_);
      }
    }

    void detach_from_waitset(eprosima::fastdds::dds::WaitSet &ws)
    {
      if (status_cond_ != nullptr)
      {
        (void)ws.detach_condition(*status_cond_);
      }
    }

    bool invoke_if_data()
    {
      if (!reader_ || !status_cond_) return false;
      auto changed = reader_->get_status_changes();
      if (changed.is_active(eprosima::fastdds::dds::StatusMask::subscription_matched()))
      {
        eprosima::fastdds::dds::SubscriptionMatchedStatus match;
        if (reader_->get_subscription_matched_status(match) == dds::RETCODE_OK)
        {
          count_.store(match.current_count, std::memory_order_relaxed);
        }
      }
      if (changed.is_active(eprosima::fastdds::dds::StatusMask::data_available()))
      {
        take_available();
        return true;
      }
      return false;
    }

    int32_t get_publisher_count() const
    {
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
      out_msg = std::move(front.message);
      info = front.info;
      return true;
    }

    bool take(T &out_msg, lwrcl::MessageInfo &info)
    {
      std::shared_ptr<T> msg_ptr;
      if (!take(msg_ptr, info) || !msg_ptr)
      {
        return false;
      }
      // Copy instead of moving so any callback holding a shared_ptr copy is never corrupted.
      out_msg = *msg_ptr;
      return true;
    }

    bool has_message() const
    {
      std::lock_guard<std::mutex> lock(*lwrcl_subscriber_mutex_);
      return !pollable_buffer_.empty();
    }

    void clear_buffer()
    {
      std::lock_guard<std::mutex> lock(*lwrcl_subscriber_mutex_);
      pollable_buffer_.clear();
    }

    size_t buffered_count() const
    {
      std::lock_guard<std::mutex> lock(*lwrcl_subscriber_mutex_);
      return pollable_buffer_.size();
    }

    bool take_loaned(LoanedSubscriptionMessage<T> &out_loaned, std::weak_ptr<void> owner = {})
    {
      std::lock_guard<std::mutex> take_lock(take_mutex_);
      return out_loaned.take_from(reader_, std::move(owner));
    }

    eprosima::fastdds::dds::DataReader *get_reader() const { return reader_; }

  private:
    struct BufferedMessage
    {
      std::shared_ptr<T> message;
      lwrcl::MessageInfo info;
    };

    void take_available()
    {
      std::lock_guard<std::mutex> take_lock(take_mutex_);
      while (reader_ != nullptr)
      {
        if (!message_ptr_)
        {
          message_ptr_ = std::make_shared<T>();
        }
        if (reader_->take_next_sample(message_ptr_.get(), &info_) != dds::RETCODE_OK)
        {
          break;
        }

        if (!info_.valid_data)
        {
          continue;
        }

        // Allocate next buffer before moving out message_ptr_ so bad_alloc cannot leave it null.
        auto next_msg = std::make_shared<T>();
        auto message_ready = std::move(message_ptr_);
        message_ptr_ = std::move(next_msg);

        if (use_poll_buffer_.load(std::memory_order_relaxed))
        {
          lwrcl::MessageInfo new_info;
          new_info.source_timestamp = std::chrono::system_clock::time_point(
              std::chrono::duration_cast<std::chrono::system_clock::duration>(
                  std::chrono::nanoseconds(info_.source_timestamp.to_ns())));
          new_info.from_intra_process = false;
          {
            std::lock_guard<std::mutex> lock(*lwrcl_subscriber_mutex_);
            pollable_buffer_.push_back(BufferedMessage{message_ready, new_info});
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
            callback_function_(message_ready);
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

    void run()
    {
      eprosima::fastdds::dds::ConditionSeq active_conditions;
      dds::Duration_t timeout{1, 0};

      while (!stop_flag_.load(std::memory_order_acquire))
      {
        dds::ReturnCode_t ret_code = wait_set_.wait(active_conditions, timeout);
        if (ret_code != dds::RETCODE_OK) continue;
        if (stop_flag_.load(std::memory_order_acquire)) return;

        for (auto *condition : active_conditions)
        {
          auto *sc = dynamic_cast<eprosima::fastdds::dds::StatusCondition *>(condition);
          if (status_cond_ != nullptr && status_cond_ == sc)
          {
            invoke_if_data();
          }
        }
      }
    }

    std::function<void(std::shared_ptr<T>)> callback_function_;
    std::shared_ptr<std::mutex> node_mutex_;
    eprosima::fastdds::dds::DataReader *reader_;
    std::atomic<bool> stop_flag_;
    std::thread waitset_thread_;
    eprosima::fastdds::dds::WaitSet wait_set_;
    eprosima::fastdds::dds::GuardCondition terminate_condition_;
    eprosima::fastdds::dds::StatusCondition *status_cond_;
    bool conditions_attached_{false};
    std::shared_ptr<T> message_ptr_;
    std::shared_ptr<std::mutex> lwrcl_subscriber_mutex_;
    std::mutex take_mutex_;
    eprosima::fastdds::dds::SampleInfo info_;
    std::deque<BufferedMessage> pollable_buffer_;
    size_t buffer_bound_;
    std::atomic<bool> use_poll_buffer_{true};
    std::atomic<int32_t> count_{0};
  };

  class ISubscription
  {
  public:
    virtual ~ISubscription() = default;
    virtual void stop() = 0;
    virtual void add_to_waitset(eprosima::fastdds::dds::WaitSet &ws) = 0;
    virtual void detach_from_waitset(eprosima::fastdds::dds::WaitSet &ws) = 0;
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
        std::shared_ptr<eprosima::fastdds::dds::DomainParticipant> participant_owner,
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
        eprosima::fastdds::dds::DomainParticipant *participant,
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
      waitset_.stop();
      waitset_.clear_buffer();
      // Detach StatusCondition from internal WaitSet BEFORE deleting DataReader.
      waitset_.detach();
      if (reader_ != nullptr && subscriber_ != nullptr)
      {
        subscriber_->delete_datareader(reader_);
        reader_ = nullptr;
      }
      if (subscriber_ != nullptr && participant_ != nullptr)
      {
        participant_->delete_subscriber(subscriber_);
        subscriber_ = nullptr;
      }
      if (topic_ != nullptr && participant_ != nullptr)
      {
        (void)participant_->delete_topic(topic_);
        topic_ = nullptr;
      }
    }

    Subscription(const Subscription &) = delete;
    Subscription &operator=(const Subscription &) = delete;
    Subscription(Subscription &&) = delete;
    Subscription &operator=(Subscription &&) = delete;

    void stop() override { waitset_.stop(); }

    void add_to_waitset(eprosima::fastdds::dds::WaitSet &ws) override
    {
      waitset_.add_to_waitset(ws);
    }

    void detach_from_waitset(eprosima::fastdds::dds::WaitSet &ws) override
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
      return waitset_.take_loaned(out_loaned, this->weak_from_this());
    }

    bool can_loan_messages() const
    {
      if (!reader_)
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

    eprosima::fastdds::dds::DataReader *get_reader() const { return reader_; }

    size_t get_message_count() const
    {
      return waitset_.buffered_count();
    }

    std::string get_topic_name() const
    {
      if (topic_)
      {
        return topic_->get_name();
      }
      return "";
    }

    int32_t get_publisher_count() const
    {
      if (!reader_)
      {
        return 0;
      }
      eprosima::fastdds::dds::SubscriptionMatchedStatus matched_status;
      if (reader_->get_subscription_matched_status(matched_status) == dds::RETCODE_OK)
      {
        return matched_status.current_count;
      }
      return 0;
    }

  private:
    Subscription(
        eprosima::fastdds::dds::DomainParticipant *participant,
        const std::string &topic_name,
        const QoS &qos,
        std::function<void(std::shared_ptr<T>)> callback_function,
        std::shared_ptr<std::mutex> node_mutex,
        std::shared_ptr<eprosima::fastdds::dds::DomainParticipant> participant_owner)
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

      using ParentType = typename ParentTypeTraits<T>::Type;
      message_type_ = lwrcl::MessageType(new ParentType());
      lwrcl::dds::TopicQos topic_qos = lwrcl::dds::TOPIC_QOS_DEFAULT();
      if (message_type_.get_type_support().register_type(participant_) != dds::RETCODE_OK)
      {
        throw std::runtime_error("Failed to register message type");
      }

      std::string type_name = message_type_.get_type_support().get_type_name();
      subscriber_ = participant_->create_subscriber(eprosima::fastdds::dds::SUBSCRIBER_QOS_DEFAULT);
      if (!subscriber_)
      {
        throw std::runtime_error("Failed to create subscriber");
      }

      eprosima::fastdds::dds::Topic *retrieved_topic =
          dynamic_cast<eprosima::fastdds::dds::Topic *>(participant_->lookup_topicdescription(topic_name));
      if (retrieved_topic == nullptr)
      {
        topic_ = participant_->create_topic(topic_name, type_name, topic_qos);
        if (!topic_)
        {
          participant_->delete_subscriber(subscriber_);
          subscriber_ = nullptr;
          throw std::runtime_error("Failed to create topic");
        }
        topic_owned_ = true;
      }
      else
      {
        if (retrieved_topic->get_type_name() != type_name)
        {
          participant_->delete_subscriber(subscriber_);
          subscriber_ = nullptr;
          throw std::runtime_error("Topic '" + topic_name + "' already exists with incompatible type '" +
                                   retrieved_topic->get_type_name() + "' (expected '" + type_name + "')");
        }
        topic_ = retrieved_topic;
        topic_owned_ = false;
      }

      eprosima::fastdds::dds::DataReaderQos reader_qos =
          subscriber_->get_default_datareader_qos();
      reader_qos.endpoint().history_memory_policy =
          rtps::PREALLOCATED_WITH_REALLOC_MEMORY_MODE;
      reader_qos.history().depth = static_cast<int32_t>(qos.get_depth());
      if (qos.get_history() == QoS::HistoryPolicy::KEEP_ALL)
      {
        reader_qos.history().kind = eprosima::fastdds::dds::KEEP_ALL_HISTORY_QOS;
      }
      else
      {
        reader_qos.history().kind = eprosima::fastdds::dds::KEEP_LAST_HISTORY_QOS;
      }
      if (qos.get_reliability() == QoS::ReliabilityPolicy::BEST_EFFORT)
      {
        reader_qos.reliability().kind = eprosima::fastdds::dds::BEST_EFFORT_RELIABILITY_QOS;
      }
      else
      {
        reader_qos.reliability().kind = eprosima::fastdds::dds::RELIABLE_RELIABILITY_QOS;
      }
      if (qos.get_durability() == QoS::DurabilityPolicy::VOLATILE)
      {
        reader_qos.durability().kind = eprosima::fastdds::dds::VOLATILE_DURABILITY_QOS;
      }
      else
      {
        reader_qos.durability().kind = eprosima::fastdds::dds::TRANSIENT_LOCAL_DURABILITY_QOS;
      }

      if (qos.get_liveliness() == QoS::LivelinessPolicy::AUTOMATIC)
      {
        reader_qos.liveliness().kind = eprosima::fastdds::dds::AUTOMATIC_LIVELINESS_QOS;
      }
      else
      {
        reader_qos.liveliness().kind = eprosima::fastdds::dds::MANUAL_BY_TOPIC_LIVELINESS_QOS;
      }

      auto liveliness_lease = qos.get_liveliness_lease_duration();
      if (!liveliness_lease.is_infinite())
      {
        reader_qos.liveliness().lease_duration.seconds = static_cast<int32_t>(liveliness_lease.sec);
        reader_qos.liveliness().lease_duration.nanosec = liveliness_lease.nsec;
      }

      auto deadline = qos.get_deadline();
      if (!deadline.is_infinite())
      {
        reader_qos.deadline().period.seconds = static_cast<int32_t>(deadline.sec);
        reader_qos.deadline().period.nanosec = deadline.nsec;
      }

      reader_qos.data_sharing().automatic();

      reader_ = subscriber_->create_datareader(
          topic_, reader_qos, nullptr, eprosima::fastdds::dds::StatusMask::all());
      if (!reader_)
      {
        if (subscriber_ != nullptr) participant_->delete_subscriber(subscriber_);
        subscriber_ = nullptr;
        if (topic_ != nullptr && topic_owned_) (void)participant_->delete_topic(topic_);
        topic_ = nullptr;
        throw std::runtime_error("Failed to create datareader");
      }

      waitset_.ready(reader_);
      waitset_.start();
    }

    std::shared_ptr<eprosima::fastdds::dds::DomainParticipant> participant_owner_;
    eprosima::fastdds::dds::DomainParticipant *participant_;
    SubscriberWaitSet<T> waitset_;
    eprosima::fastdds::dds::Topic *topic_;
    eprosima::fastdds::dds::Subscriber *subscriber_;
    eprosima::fastdds::dds::DataReader *reader_;
    lwrcl::MessageType message_type_;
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
