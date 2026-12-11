#ifndef LWRCL_SUBSCRIBER_HPP_
#define LWRCL_SUBSCRIBER_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "adaptive_autosar_header.hpp"
#include <lwrcl_autosar_proxy_skeleton.hpp>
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

    explicit LoanedSubscriptionMessage(ara::com::SamplePtr<T> sample) noexcept
        : sample_(std::move(sample)),
          is_valid_(sample_ != nullptr)
    {
    }

    ~LoanedSubscriptionMessage() = default;

    LoanedSubscriptionMessage(const LoanedSubscriptionMessage &) = delete;
    LoanedSubscriptionMessage &operator=(const LoanedSubscriptionMessage &) = delete;

    LoanedSubscriptionMessage(LoanedSubscriptionMessage &&other) noexcept
        : sample_(std::move(other.sample_)),
          mutable_copy_(std::move(other.mutable_copy_)),
          is_valid_(other.is_valid_)
    {
      other.is_valid_ = false;
    }

    LoanedSubscriptionMessage &operator=(LoanedSubscriptionMessage &&other) noexcept
    {
      if (this != &other)
      {
        sample_ = std::move(other.sample_);
        mutable_copy_ = std::move(other.mutable_copy_);
        is_valid_ = other.is_valid_;
        other.is_valid_ = false;
      }
      return *this;
    }

    bool is_valid() const
    {
      return is_valid_ && sample_ != nullptr;
    }

    explicit operator bool() const
    {
      return is_valid();
    }

    T &get()
    {
      if (!is_valid())
      {
        throw std::runtime_error("Attempting to access invalid loaned message");
      }
      if (!mutable_copy_)
      {
        if (!sample_)
        {
          throw std::runtime_error("Attempting to access invalid loaned message");
        }
        mutable_copy_ = std::make_unique<T>(*sample_);
      }
      return *mutable_copy_;
    }

    const T &get() const
    {
      if (!is_valid())
      {
        throw std::runtime_error("Attempting to access invalid loaned message");
      }
      if (mutable_copy_)
      {
        return *mutable_copy_;
      }
      return *sample_;
    }

    T *operator->() { return &get(); }
    const T *operator->() const { return &get(); }
    T &operator*() { return get(); }
    const T &operator*() const { return get(); }

    SampleInfo get_sample_info() const
    {
      return SampleInfo{is_valid()};
    }

    void release()
    {
      sample_.reset();
      mutable_copy_.reset();
      is_valid_ = false;
    }

  private:
    ara::com::SamplePtr<T> sample_;
    std::unique_ptr<T> mutable_copy_;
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
          node_cv_(),
          node_cv_mutex_(),
          node_data_pending_(nullptr),
          proxy_(nullptr),
          stop_flag_(false),
          waitset_thread_(),
          proxy_mutex_(),
          data_cv_mutex_(),
          data_cv_(),
          data_pending_(false),
          lwrcl_subscriber_mutex_(std::make_shared<std::mutex>()),
          buffer_(),
          buffer_bound_(buffer_bound > 0 ? buffer_bound : 1),
          count_(0)
    {
    }

    ~SubscriberWaitSet() { stop(); }

    SubscriberWaitSet(const SubscriberWaitSet &) = delete;
    SubscriberWaitSet &operator=(const SubscriberWaitSet &) = delete;
    SubscriberWaitSet(SubscriberWaitSet &&) = delete;
    SubscriberWaitSet &operator=(SubscriberWaitSet &&) = delete;

    void ready(std::unique_ptr<autosar_generated::TopicEventProxy<T>> proxy)
    {
      std::lock_guard<std::mutex> proxy_lock(proxy_mutex_);
      proxy_ = std::move(proxy);
      stop_flag_.store(false);
    }

    void start()
    {
      {
        std::lock_guard<std::mutex> proxy_lock(proxy_mutex_);
        if (proxy_)
        {
          proxy_->Event.SetReceiveHandler([this]() {
            {
              std::lock_guard<std::mutex> lk(data_cv_mutex_);
              data_pending_ = true;
            }
            data_cv_.notify_one();
          });
        }
      }
      waitset_thread_ = std::thread(&SubscriberWaitSet::run, this);
    }

    void stop()
    {
      {
        std::lock_guard<std::mutex> lk(data_cv_mutex_);
        stop_flag_.store(true);
      }
      data_cv_.notify_all();

      if (waitset_thread_.joinable())
      {
        if (waitset_thread_.get_id() != std::this_thread::get_id())
        {
          waitset_thread_.join();
        }
        else
        {
          waitset_thread_.detach();
        }
      }

      std::lock_guard<std::mutex> proxy_lock(proxy_mutex_);
      if (proxy_)
      {
        try
        {
          proxy_->Event.UnsetReceiveHandler();
          proxy_->Event.Unsubscribe();
        }
        catch (...)
        {
        }
        proxy_.reset();
      }
    }

    // Register with the Node-level wakeup condition variable.
    // Stops the per-subscription thread so Node::spin() drives dispatch.
    void add_to_waitset(
        std::shared_ptr<std::condition_variable> cv,
        std::shared_ptr<std::mutex> cv_mutex,
        std::shared_ptr<std::atomic<bool>> pending)
    {
      // Stop per-subscription thread first without destroying proxy_.
      {
        std::lock_guard<std::mutex> lk(data_cv_mutex_);
        stop_flag_.store(true);
      }
      data_cv_.notify_all();
      if (waitset_thread_.joinable())
      {
        if (waitset_thread_.get_id() != std::this_thread::get_id())
        {
          waitset_thread_.join();
        }
        else
        {
          waitset_thread_.detach();
        }
      }

      use_poll_buffer_.store(false, std::memory_order_relaxed);
      std::lock_guard<std::mutex> proxy_lock(proxy_mutex_);
      node_cv_ = std::move(cv);
      node_cv_mutex_ = std::move(cv_mutex);
      node_data_pending_ = std::move(pending);

      if (proxy_)
      {
        proxy_->Event.UnsetReceiveHandler();
        if (proxy_->Event.GetSubscriptionState() != ara::com::SubscriptionState::kSubscribed)
        {
          proxy_->Event.Subscribe(buffer_bound_);
        }
        auto weak_cv = std::weak_ptr<std::condition_variable>(node_cv_);
        auto weak_cv_mtx = std::weak_ptr<std::mutex>(node_cv_mutex_);
        auto weak_pending = std::weak_ptr<std::atomic<bool>>(node_data_pending_);
        proxy_->Event.SetReceiveHandler([weak_cv, weak_cv_mtx, weak_pending]() {
          auto pending_sp = weak_pending.lock();
          auto cv_mtx_sp = weak_cv_mtx.lock();
          auto cv_sp = weak_cv.lock();
          if (cv_mtx_sp)
          {
            std::lock_guard<std::mutex> lk(*cv_mtx_sp);
            if (pending_sp)
            {
              pending_sp->store(true);
            }
          }
          else if (pending_sp)
          {
            pending_sp->store(true);
          }
          if (cv_sp)
          {
            cv_sp->notify_all();
          }
        });
      }
    }

    // Invoke callback for any available data (called from Node::spin() after wakeup).
    // Returns true if any data was processed.
    bool invoke_if_data()
    {
      try
      {
        return run_once(true);
      }
      catch (const std::exception &e)
      {
        std::cerr << "Exception in invoke_if_data: " << e.what() << std::endl;
        return false;
      }
    }

    int32_t get_publisher_count() const
    {
      return count_.load();
    }

    bool take(std::shared_ptr<T> &out_msg, lwrcl::MessageInfo &info)
    {
      std::lock_guard<std::mutex> lock(*lwrcl_subscriber_mutex_);
      if (buffer_.empty())
      {
        return false;
      }
      auto front = std::move(buffer_.front());
      buffer_.pop_front();
      out_msg = std::move(front.message);
      info = front.info;
      return true;
    }

    bool take(T &out_msg, lwrcl::MessageInfo &info)
    {
      std::shared_ptr<T> msg_ptr;
      if (!take(msg_ptr, info))
      {
        return false;
      }
      if (!msg_ptr)
      {
        return false;
      }
      // Copy rather than move out of shared_ptr in case callback also holds a reference.
      out_msg = *msg_ptr;
      return true;
    }

    bool has_message() const
    {
      std::lock_guard<std::mutex> lock(*lwrcl_subscriber_mutex_);
      return !buffer_.empty();
    }

    size_t buffered_count() const
    {
      std::lock_guard<std::mutex> lock(*lwrcl_subscriber_mutex_);
      return buffer_.size();
    }

    bool take_loaned(LoanedSubscriptionMessage<T> &out_loaned)
    {
      auto try_pop = [&]() -> bool {
        std::lock_guard<std::mutex> lock(*lwrcl_subscriber_mutex_);
        while (!buffer_.empty())
        {
          auto entry = std::move(buffer_.front());
          buffer_.pop_front();
          if (entry.loaned_sample)
          {
            out_loaned = LoanedSubscriptionMessage<T>(std::move(entry.loaned_sample));
            return out_loaned.is_valid();
          }
        }
        return false;
      };

      if (try_pop())
      {
        return true;
      }

      // Poll proxy without firing user callback (avoids reentrant deadlock if
      // take_loaned() is called from inside a callback or polling loop).
      if (!run_once(false))
      {
        return false;
      }

      return try_pop();
    }

  private:
    struct BufferedEntry
    {
      std::shared_ptr<T> message;
      lwrcl::MessageInfo info;
      ara::com::SamplePtr<T> loaned_sample;
    };

    void invoke_callbacks(const std::vector<std::shared_ptr<T>> &messages)
    {
      if (!callback_function_ || messages.empty())
      {
        return;
      }
      for (const auto &message : messages)
      {
        std::lock_guard<std::mutex> lock(*node_mutex_);
        try
        {
          callback_function_(message);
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

    // Drain new samples from proxy_ under proxy_mutex_, buffer them, and then
    // release proxy_mutex_ BEFORE invoking callbacks (prevents AB-BA deadlock).
    bool run_once(bool dispatch_callbacks)
    {
      std::vector<std::shared_ptr<T>> to_dispatch;
      bool got_data = false;

      {
        std::lock_guard<std::mutex> proxy_lock(proxy_mutex_);
        if (!proxy_)
        {
          return false;
        }

        const auto state = proxy_->Event.GetSubscriptionState();
        count_.store(state == ara::com::SubscriptionState::kSubscribed ? 1 : 0);

        // Use max size_t so CycloneDDS reader.take() does not silently drop excess samples.
        (void)proxy_->Event.GetNewSamples(
            [this, &got_data, &to_dispatch, dispatch_callbacks](ara::com::SamplePtr<T> payload_sample) {
              if (!payload_sample)
              {
                return;
              }

              got_data = true;
              auto message = std::make_shared<T>(*payload_sample);

              // Once the node's spin() owns this subscription the callback is
              // the only consumer: skip the poll buffer so the transport sample
              // (an iceoryx/DDS loan) is released right away.
              const bool buffer_for_poll =
                  !dispatch_callbacks || !callback_function_ ||
                  use_poll_buffer_.load(std::memory_order_relaxed);
              if (buffer_for_poll)
              {
                lwrcl::MessageInfo new_info;
                new_info.source_timestamp = std::chrono::system_clock::now();
                new_info.from_intra_process = false;
                std::lock_guard<std::mutex> lock(*lwrcl_subscriber_mutex_);
                buffer_.push_back(BufferedEntry{message, new_info, std::move(payload_sample)});
                while (buffer_.size() > buffer_bound_)
                {
                  buffer_.pop_front();
                }
              }

              if (dispatch_callbacks)
              {
                to_dispatch.push_back(std::move(message));
              }
            },
            std::numeric_limits<std::size_t>::max());
      }

      if (dispatch_callbacks)
      {
        invoke_callbacks(to_dispatch);
      }
      return got_data;
    }

    void run()
    {
      while (!stop_flag_.load())
      {
        {
          std::unique_lock<std::mutex> lk(data_cv_mutex_);
          data_cv_.wait_for(lk, std::chrono::milliseconds(100),
                            [this] { return data_pending_ || stop_flag_.load(); });
          data_pending_ = false;
        }

        if (stop_flag_.load())
        {
          break;
        }

        try
        {
          run_once(true);
        }
        catch (const std::exception &e)
        {
          std::cerr << "Exception in SubscriberWaitSet: " << e.what() << std::endl;
        }
      }
    }

    std::function<void(std::shared_ptr<T>)> callback_function_;
    std::shared_ptr<std::mutex> node_mutex_;
    std::shared_ptr<std::condition_variable> node_cv_;
    std::shared_ptr<std::mutex> node_cv_mutex_;
    std::shared_ptr<std::atomic<bool>> node_data_pending_;
    std::unique_ptr<autosar_generated::TopicEventProxy<T>> proxy_;
    std::atomic<bool> stop_flag_;
    std::thread waitset_thread_;
    std::mutex proxy_mutex_;
    std::mutex data_cv_mutex_;
    std::condition_variable data_cv_;
    bool data_pending_{false};

    std::shared_ptr<std::mutex> lwrcl_subscriber_mutex_;
    std::deque<BufferedEntry> buffer_;
    size_t buffer_bound_;
    std::atomic<bool> use_poll_buffer_{true};
    std::atomic<int32_t> count_{0};
  };

  class ISubscription
  {
  public:
    virtual ~ISubscription() = default;
    virtual void stop() = 0;
    virtual void add_to_waitset(
        std::shared_ptr<std::condition_variable> cv,
        std::shared_ptr<std::mutex> cv_mutex,
        std::shared_ptr<std::atomic<bool>> pending) = 0;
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
        AutosarDomainParticipant *participant, const std::string &topic_name,
        const QoS &qos, std::function<void(std::shared_ptr<T>)> callback_function,
        std::shared_ptr<std::mutex> node_mutex)
        : waitset_(std::move(callback_function), std::move(node_mutex), pollable_buffer_bound(qos)),
          sample_count_(pollable_buffer_bound(qos)),
          topic_name_(topic_name)
    {
      (void)participant;

      try
      {
        initialize_adapter();
        waitset_.start();
      }
      catch (const std::exception &e)
      {
        throw std::runtime_error("Failed to create subscription: " + std::string(e.what()));
      }
    }

    ~Subscription()
    {
      waitset_.stop();
    }

    Subscription(const Subscription &) = delete;
    Subscription &operator=(const Subscription &) = delete;
    Subscription(Subscription &&) = delete;
    Subscription &operator=(Subscription &&) = delete;

    int32_t get_publisher_count() const
    {
      return waitset_.get_publisher_count();
    }

    void stop() override
    {
      waitset_.stop();
    }

    void add_to_waitset(
        std::shared_ptr<std::condition_variable> cv,
        std::shared_ptr<std::mutex> cv_mutex,
        std::shared_ptr<std::atomic<bool>> pending) override
    {
      waitset_.add_to_waitset(std::move(cv), std::move(cv_mutex), std::move(pending));
    }

    bool invoke_if_data() override
    {
      return waitset_.invoke_if_data();
    }

    bool take(T &out_msg, lwrcl::MessageInfo &info)
    {
      return waitset_.take(out_msg, info);
    }

    bool has_message() const
    {
      return waitset_.has_message();
    }

    // Alias for rclcpp compatibility
    bool has_data() const { return has_message(); }

    bool take_loaned_message(LoanedSubscriptionMessage<T> &out_loaned)
    {
      return waitset_.take_loaned(out_loaned);
    }

    // Loaned API is always available; runtime binding decides copy/zero-copy path.
    bool can_loan_messages() const
    {
      return true;
    }

    // Get the number of messages waiting in the pollable buffer
    size_t get_message_count() const
    {
      return waitset_.buffered_count();
    }

    std::string get_topic_name() const
    {
      return topic_name_;
    }

  private:
    void initialize_adapter()
    {
      auto proxy = std::make_unique<autosar_generated::TopicEventProxy<T>>(topic_name_);
      proxy->Event.Subscribe(sample_count_);
      waitset_.ready(std::move(proxy));
    }

    SubscriberWaitSet<T> waitset_;
    size_t sample_count_;
    std::string topic_name_;
  };

  class WaitSet
  {
  public:
    WaitSet() = default;

    template <typename T>
    WaitSet(std::initializer_list<std::shared_ptr<Subscription<T>>> init_list)
    {
      for (auto &sub : init_list)
      {
        add_subscription<T>(sub);
      }
    }

    template <typename T>
    void add_subscription(std::shared_ptr<Subscription<T>> sub)
    {
      if (!sub)
      {
        throw std::invalid_argument("Subscription pointer must not be null");
      }
      SubscriptionHolder holder;
      holder.has_message = [sub]() -> bool { return sub->has_message(); };
      holder.take = [sub](void *data_ptr, MessageInfo &info) -> bool {
        if (!data_ptr)
        {
          return false;
        }
        T *typed_ptr = static_cast<T *>(data_ptr);
        return sub->take(*typed_ptr, info);
      };
      subs_.push_back(std::move(holder));
    }

    WaitResult wait()
    {
      return wait_for(std::chrono::nanoseconds(-1));
    }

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

    const std::vector<SubscriptionHolder> &get_subscriptions() const
    {
      return subs_;
    }

  private:
    std::vector<SubscriptionHolder> subs_;
  };
} // namespace lwrcl

#endif // LWRCL_SUBSCRIBER_HPP_
