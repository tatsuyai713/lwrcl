#ifndef LWRCL_SUBSCRIBER_HPP_
#define LWRCL_SUBSCRIBER_HPP_

#include "core/dds_callback_scope.hpp"
#include "core/dds_rpc.hpp"
#include "core/message_queue.hpp"
#include "core/polling_wait_set.hpp"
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

#include "fast_dds_header.hpp"
#include <fastdds/rtps/common/WriteParams.hpp>
#include <cstring>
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

    void assign_copy(std::shared_ptr<T> value)
    {
      release();
      auto info = std::make_shared<eprosima::fastdds::dds::SampleInfo>();
      info->valid_data = true;
      shared_info_ = std::move(info);
      shared_message_ = std::move(value);
      is_valid_ = shared_message_ != nullptr;
    }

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
      const std::weak_ptr<void> empty;
      const bool tracked = reader_owner.owner_before(empty) || empty.owner_before(reader_owner);
      auto keep_alive = reader_owner.lock();
      if (tracked && !keep_alive) return false;
      // Reusing the last outstanding loan must not invalidate its own reader.
      if (!tracked && reader == reader_) keep_alive = reader_owner_;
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
        reader_owner_ = std::move(keep_alive);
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
        if (reader_->return_loan(data_seq_, info_seq_) != dds::RETCODE_OK)
        {
          std::cerr << "Warning: Failed to return loan to DataReader" << std::endl;
        }
      }
      reader_ = nullptr;
      reader_owner_.reset();
      shared_message_.reset();
      shared_info_.reset();
      is_valid_ = false;
    }

  private:
    eprosima::fastdds::dds::DataReader *reader_ = nullptr;
    std::shared_ptr<void> reader_owner_;
    eprosima::fastdds::dds::LoanableSequence<T> data_seq_;
    eprosima::fastdds::dds::SampleInfoSeq info_seq_;
    std::shared_ptr<T> shared_message_;
    std::shared_ptr<eprosima::fastdds::dds::SampleInfo> shared_info_;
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
    using Callback = std::function<void(std::shared_ptr<T>, const dds::SampleInfo &)>;
    SubscriberWaitSet(
        Callback callback_function,
        std::shared_ptr<std::mutex> node_mutex,
        size_t buffer_bound = MAX_POLLABLE_BUFFER_SIZE, bool pollable = true)
        : callback_function_(std::move(callback_function)),
          node_mutex_(std::move(node_mutex)),
          reader_(nullptr),
          stop_flag_(false),
          waitset_thread_(),
          wait_set_(),
          terminate_condition_(),
          status_cond_(nullptr),
          message_ptr_(std::make_shared<T>()),
          pollable_buffer_(),
          buffer_bound_(buffer_bound > 0 ? buffer_bound : 1),
          use_poll_buffer_(pollable),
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

    void ready(std::shared_ptr<eprosima::fastdds::dds::DataReader> reader)
    {
      reader_ = std::move(reader);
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
      waitset_thread_ = std::thread(&SubscriberWaitSet::run, this->shared_from_this());
    }

    bool is_stopped() const { return cancelled_.load(std::memory_order_acquire); }

    void stop(bool handover = false)
    {
      if (!handover) cancelled_.store(true, std::memory_order_release);
      stop_flag_.store(true, std::memory_order_release);
      terminate_condition_.set_trigger_value(true);
      std::thread worker;
      {
        std::lock_guard<std::mutex> lock(worker_mutex_);
        worker = std::move(waitset_thread_);
      }
      if (!worker.joinable()) return;
      // run() holds a reference until its last use of the reader and conditions.
      if (worker.get_id() == std::this_thread::get_id()) worker.detach();
      else worker.join();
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
      stop(true);
      if (is_stopped()) return;
      if (callback_function_) use_poll_buffer_.store(false, std::memory_order_relaxed);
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

    bool invoke_if_data(bool background = false)
    {
      if (is_stopped() || !reader_ || !status_cond_) return false;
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
        return take_available(background);
      }
      return false;
    }

    int32_t get_publisher_count() const
    {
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

    void clear_buffer()
    {
      std::unique_lock<std::mutex> lock(buffer_mutex_);
      auto released = std::exchange(pollable_buffer_, {});
      buffered_size_.store(0, std::memory_order_relaxed);
      lock.unlock();  // Destroy queued messages outside the buffer lock.
    }

    size_t buffered_count() const
    {
      return buffered_size_.load(std::memory_order_relaxed);
    }

    bool take_loaned(LoanedSubscriptionMessage<T> &out_loaned)
    {
      // Releasing a copied sample can invoke a user-defined deleter.
      out_loaned.release();
      std::lock_guard<std::mutex> take_lock(take_mutex_);
      return out_loaned.take_from(reader_.get(), reader_);
    }

    eprosima::fastdds::dds::DataReader *get_reader() const { return reader_.get(); }

  private:
    bool take_available(bool background)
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
      bool taken = false;
      while (!is_stopped() && !(background && stop_flag_.load(std::memory_order_acquire)))
      {
        {
          std::lock_guard<std::mutex> take_lock(take_mutex_);
          if (reader_->take_next_sample(message_ptr_.get(), &info_) != dds::RETCODE_OK) break;
        }
        taken = true;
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
          // A mutable callback can run concurrently with take().
          auto queued = callback_function_ ? std::make_shared<T>(*message_ready) : std::move(message_ready);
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
            // The callback holding the group mutex can itself be stopping us.
            while (!lock.try_lock())
            {
              if (is_stopped()) return taken;
              std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
          }
          if (is_stopped()) return taken;
          try
          {
            detail::DdsCallbackScope scope(node_mutex_.get());
            callback_function_(message_ready, info_);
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
      return taken;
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
            invoke_if_data(true);
          }
        }
      }
    }

    Callback callback_function_;
    std::shared_ptr<std::mutex> node_mutex_;
    std::shared_ptr<eprosima::fastdds::dds::DataReader> reader_;
    std::atomic_flag dispatching_ = ATOMIC_FLAG_INIT;
    std::atomic<bool> cancelled_{false};
    std::mutex worker_mutex_;
    std::atomic<bool> stop_flag_;
    std::thread waitset_thread_;
    eprosima::fastdds::dds::WaitSet wait_set_;
    eprosima::fastdds::dds::GuardCondition terminate_condition_;
    eprosima::fastdds::dds::StatusCondition *status_cond_;
    bool conditions_attached_{false};
    std::shared_ptr<T> message_ptr_;
    std::mutex buffer_mutex_;
    // Pollers only need a size snapshot. Publish it under buffer_mutex_;
    // accessing the queue itself still requires the lock.
    std::atomic<size_t> buffered_size_{0};
    std::mutex take_mutex_;
    eprosima::fastdds::dds::SampleInfo info_;
    core::MessageQueue<T> pollable_buffer_;
    size_t buffer_bound_;
    std::atomic<bool> use_poll_buffer_{true};
    std::atomic<int32_t> count_{0};
  };

  class ISubscription
  {
  public:

    using SharedPtr = std::shared_ptr<ISubscription>;
    virtual ~ISubscription() = default;
    virtual void stop() = 0;
    virtual bool is_stopped() const { return false; }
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

    // Internal RPC readers dispatch directly and never expose a polling queue.
    struct RpcCallback { typename SubscriberWaitSet<T>::Callback invoke; };

    // Fast DDS associates each write with its writer GUID and sequence number.
    // Carry both through DDS metadata, leaving the ROS message types unchanged.
    struct Rpc
    {
      using Identity = eprosima::fastdds::rtps::SampleIdentity;
      static constexpr bool correlated = true;

      template<class Callback>
      static RpcCallback on_request(Callback callback)
      {
        return {[callback = std::move(callback)](std::shared_ptr<T> request, const dds::SampleInfo &info) {
          callback(std::move(request), info.sample_identity);
        }};
      }

      template<class Callback>
      static RpcCallback on_response(Callback callback)
      {
        return {[callback = std::move(callback)](std::shared_ptr<T> response, const dds::SampleInfo &info) {
          callback(std::move(response), info.related_sample_identity);
        }};
      }

      static rmw_request_id_t header(const Identity &id)
      {
        rmw_request_id_t result{};
        const auto &guid = id.writer_guid();
        std::memcpy(result.writer_guid, guid.guidPrefix.value, 12);
        std::memcpy(result.writer_guid + 12, guid.entityId.value, 4);
        result.sequence_number = static_cast<int64_t>(id.sequence_number().to64long());
        return result;
      }

      static Identity identity(const rmw_request_id_t &header)
      {
        Identity result;
        auto &guid = result.writer_guid();
        std::memcpy(guid.guidPrefix.value, header.writer_guid, 12);
        std::memcpy(guid.entityId.value, header.writer_guid + 12, 4);
        result.sequence_number(eprosima::fastdds::rtps::SequenceNumber_t(
            static_cast<uint64_t>(header.sequence_number)));
        return result;
      }

      template<class Writer, class Request>
      static Identity send(Writer &writer, Request &request)
      {
        eprosima::fastdds::rtps::WriteParams params;
        if (writer.get_writer()->write(&request, params) != dds::RETCODE_OK)
          throw std::runtime_error("Failed to publish service request");
        return params.sample_identity();
      }

      template<class Writer, class Response>
      static void reply(Writer &writer, const Response &response, const Identity &id)
      {
        eprosima::fastdds::rtps::WriteParams params;
        params.related_sample_identity(id);
        if (writer.get_writer()->write(&response, params) != dds::RETCODE_OK)
          throw std::runtime_error("Failed to publish service response");
      }
    };

    Subscription(
        std::shared_ptr<eprosima::fastdds::dds::DomainParticipant> participant_owner,
        const std::string &topic_name,
        const QoS &qos,
        std::function<void(std::shared_ptr<T>)> callback_function,
        std::shared_ptr<std::mutex> node_mutex)
        : Subscription(
              participant_owner.get(), topic_name, qos, without_info(std::move(callback_function)),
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
              participant, topic_name, qos, without_info(std::move(callback_function)),
              std::move(node_mutex), nullptr)
    {
    }

    Subscription(
        std::shared_ptr<eprosima::fastdds::dds::DomainParticipant> participant_owner,
        const std::string &topic_name,
        const QoS &qos,
        RpcCallback callback_function,
        std::shared_ptr<std::mutex> node_mutex)
        : Subscription(
              participant_owner.get(), topic_name, qos, std::move(callback_function.invoke),
              std::move(node_mutex), participant_owner, false)
    {
    }

    Subscription(
        eprosima::fastdds::dds::DomainParticipant *participant,
        const std::string &topic_name,
        const QoS &qos,
        RpcCallback callback_function,
        std::shared_ptr<std::mutex> node_mutex)
        : Subscription(
              participant, topic_name, qos, std::move(callback_function.invoke),
              std::move(node_mutex), nullptr, false)
    {
    }

    ~Subscription() override { waitset_->stop(); }

    Subscription(const Subscription &) = delete;
    Subscription &operator=(const Subscription &) = delete;
    Subscription(Subscription &&) = delete;
    Subscription &operator=(Subscription &&) = delete;

    void stop() override { waitset_->stop(); }
    bool is_stopped() const override { return waitset_->is_stopped(); }

    void add_to_waitset(eprosima::fastdds::dds::WaitSet &ws) override
    {
      waitset_->add_to_waitset(ws);
    }

    void detach_from_waitset(eprosima::fastdds::dds::WaitSet &ws) override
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
      return waitset_->buffered_count();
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
    static typename SubscriberWaitSet<T>::Callback without_info(std::function<void(std::shared_ptr<T>)> callback)
    {
      if (!callback) return {};
      return [callback = std::move(callback)](std::shared_ptr<T> msg, const dds::SampleInfo &) {
        callback(std::move(msg));
      };
    }

    Subscription(
        eprosima::fastdds::dds::DomainParticipant *participant,
        const std::string &topic_name,
        const QoS &qos,
        typename SubscriberWaitSet<T>::Callback callback_function,
        std::shared_ptr<std::mutex> node_mutex,
        std::shared_ptr<eprosima::fastdds::dds::DomainParticipant> participant_owner,
        bool pollable = true)
        : participant_owner_(std::move(participant_owner)),
          participant_(participant),
          waitset_(std::make_shared<SubscriberWaitSet<T>>(
              std::move(callback_function), std::move(node_mutex), pollable_buffer_bound(qos), pollable)),
          topic_(nullptr),
          subscriber_(nullptr),
          reader_(nullptr),
          topic_owned_(false)
    {
      const auto history_depth = ::lwrcl::detail::dds_history_depth(qos);
      ::lwrcl::detail::validate_dds_durations(qos, false);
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
      reader_qos.history().depth = history_depth;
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

      // Fast DDS owns the raw endpoints. Keep their parent alive until both
      // the receive thread and every outstanding loan are finished.
      auto release_reader = [owner = participant_owner_, participant = participant_,
                             subscriber = subscriber_, topic = topic_](dds::DataReader *reader) {
        subscriber->delete_datareader(reader);
        participant->delete_subscriber(subscriber);
        (void)participant->delete_topic(topic);
      };
      waitset_->ready(std::shared_ptr<dds::DataReader>(reader_, std::move(release_reader)));
      waitset_->start();
    }

    std::shared_ptr<eprosima::fastdds::dds::DomainParticipant> participant_owner_;
    eprosima::fastdds::dds::DomainParticipant *participant_;
    std::shared_ptr<SubscriberWaitSet<T>> waitset_;
    eprosima::fastdds::dds::Topic *topic_;
    eprosima::fastdds::dds::Subscriber *subscriber_;
    eprosima::fastdds::dds::DataReader *reader_;
    lwrcl::MessageType message_type_;
    bool topic_owned_;
  };

  class WaitSet : public core::PollingWaitSet<Subscription, SubscriptionHolder, ok>
  {
  public:
    using PollingWaitSet::PollingWaitSet;
  };
} // namespace lwrcl

#endif // LWRCL_SUBSCRIBER_HPP_
