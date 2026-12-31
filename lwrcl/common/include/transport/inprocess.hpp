#pragma once

#include <algorithm>
#include <array>
#include <deque>
#include <forward_list>
#include <iterator>
#include <map>
#include <optional>
#include <set>
#include <typeindex>
#include <vector>
#include "core/executor.hpp"
#include "memory/buffer_handle.hpp"
#ifdef __linux__
#include "transport/uds.hpp"
#endif
#include "core/node_topics.hpp"
#include "core/publisher_types.hpp"
#include "core/subscription_types.hpp"

namespace lwrcl::inprocess
{
  class Pending
  {
  public:
    using SharedPtr = std::shared_ptr<Pending>;
    virtual ~Pending() = default;
    virtual bool invoke_one() = 0;
    virtual bool invoke_queued() { return invoke_one(); }
#ifdef __linux__
    virtual bool has_queued() { return false; }
#endif
  };

  template <class T>
  class Subscription final : public Pending
  {
  public:
    using SharedPtr = std::shared_ptr<Subscription<T>>;
  private:
    std::string topic_;
    std::function<int32_t()> writer_count_;
    using Sample = std::shared_ptr<const T>;
    std::function<void(Sample, const MessageInfo &)> callback_;
    std::shared_ptr<CallbackGroup> group_;
    std::shared_ptr<std::mutex> group_mutex_;
    std::mutex mutex_;
    // Keep the common one-sample queue inline. Only a backlog needs a deque.
    using Item = std::pair<Sample, MessageInfo>;
    std::optional<Item> head_;
    std::unique_ptr<std::deque<Item>> backlog_;

    Item pop_locked()
    {
      auto item = std::move(*head_);
      if (backlog_ && !backlog_->empty())
      {
        *head_ = std::move(backlog_->front());
        backlog_->pop_front();
      }
      else head_.reset();
      return item;
    }

    const size_t limit_;
#ifdef __linux__
    std::shared_ptr<native::WaitSet> wake_;
    std::unique_ptr<native::Receiver> receiver_;
    std::string key_;
    std::mutex collect_mutex_;
    native::Packet incoming_;

    void collect(BufferHandle *deferred = nullptr)
    {
      if constexpr (native::has_codec<T>)
      {
        if (!receiver_) return;
        // A WaitSet and the executor can check readiness at the same time.
        std::unique_lock<std::mutex> guard(collect_mutex_, std::try_to_lock);
        if (!guard.owns_lock()) return;
        // Bound a pass even when the sender never stops.
        for (int i = 0; i < 64; ++i)
        {
          auto &packet = incoming_;
          packet.payload = {};
          try
          {
            if (!receiver_->receive(packet, native::consumes_inline<T>, native::unaligned_inline<T>)) break;
            native::Reader input(packet.metadata);
            if (!input.matches(key_)) continue;
            MessageInfo info;
            switch (packet.payload.kind())
            {
              case BufferKind::SharedMemory: info.delivery_path = DeliveryPath::SharedMemory; break;
              case BufferKind::DmaBuf: info.delivery_path = DeliveryPath::DmaBuf; break;
              default: info.delivery_path = DeliveryPath::Uds; break;
            }
            info.source_timestamp = std::chrono::system_clock::time_point(
                std::chrono::duration_cast<std::chrono::system_clock::duration>(
                    std::chrono::nanoseconds(input.get<int64_t>())));
            info.sequence_number = input.get<uint64_t>();
            std::shared_ptr<const T> value;
            if (input.get<uint8_t>())
              value = native::mapped_sample<T>(packet.payload);
            else
              value = native::decode_sample<T>(input, packet.payload);
            if (input.remaining()) continue;
            enqueue(std::move(value), info);
            // Release at most one sealed mapping after callback dispatch.
            // DMA-BUF synchronization and explicit take() remain synchronous.
            if (deferred && packet.payload.kind() == BufferKind::SharedMemory)
              *deferred = std::move(packet.payload);
          }
          catch (const std::invalid_argument &) { ++rejected_; }
          catch (const std::system_error &) { ++rejected_; }
        }
        incoming_.payload = {};
      }
    }
    std::atomic<size_t> rejected_{0};
#endif

  public:
    template <class Callback>
    Subscription(const QoS &qos, Callback callback)
        : limit_(qos.history() == QoS::HistoryPolicy::KEEP_ALL ? 0 : qos.get_depth())
    {
      if constexpr (std::is_invocable_v<Callback &, Sample, const MessageInfo &>)
        callback_ = std::move(callback);
      else if constexpr (std::is_invocable_v<Callback &, const T &, const MessageInfo &>)
        callback_ = [cb = std::move(callback)](Sample msg, const MessageInfo &info) mutable { cb(*msg, info); };
      else if constexpr (std::is_invocable_v<Callback &, std::shared_ptr<T>, const MessageInfo &>)
        callback_ = [cb = std::move(callback)](Sample msg, const MessageInfo &info) mutable {
          cb(std::make_shared<T>(*msg), info);
        };
      else if constexpr (std::is_invocable_v<Callback &, std::unique_ptr<T>, const MessageInfo &>)
        callback_ = [cb = std::move(callback)](Sample msg, const MessageInfo &info) mutable {
          cb(std::make_unique<T>(*msg), info);
        };
      else if constexpr (std::is_invocable_v<Callback &, Sample>)
        callback_ = [cb = std::move(callback)](Sample msg, const auto &) mutable { cb(std::move(msg)); };
      else if constexpr (std::is_invocable_v<Callback &, const T &>)
        callback_ = [cb = std::move(callback)](Sample msg, const auto &) mutable { cb(*msg); };
      else if constexpr (std::is_invocable_v<Callback &, std::shared_ptr<T>>)
        callback_ = [cb = std::move(callback)](Sample msg, const auto &) mutable {
          cb(std::make_shared<T>(*msg));
        };
      else
      {
        static_assert(std::is_invocable_v<Callback &, std::unique_ptr<T>>,
                      "Unsupported in-process subscription callback");
        callback_ = [cb = std::move(callback)](Sample msg, const auto &) mutable {
          cb(std::make_unique<T>(*msg));
        };
      }
    }

#ifdef __linux__
    void connect(std::shared_ptr<native::WaitSet> wake, const native::Domain *domain,
                 const std::string &topic)
    {
      wake_ = std::move(wake);
      if (!domain) return;
      if constexpr (!native::has_codec<T>)
        throw std::invalid_argument("IPC subscription requires a native::Codec<T>");
      key_ = native::channel<T>(topic);
      receiver_ = domain->listen(key_, wake_.get());
    }
    // A concurrent executor can drain the initial notification between
    // graph attachment and insertion in the node's dispatch list.
    void rearm_after_registration()
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (head_ && wake_) wake_->notify();
    }
    bool has_queued() override
    {
      std::lock_guard<std::mutex> lock(mutex_);
      return head_.has_value();
    }
    size_t rejected_packets() const { return rejected_.load(); }
#endif

    void set_discovery(std::string topic, std::function<int32_t()> count)
    {
      topic_ = std::move(topic);
      writer_count_ = std::move(count);
    }

    const std::string &get_topic_name() const { return topic_; }
    int32_t get_publisher_count() const { return writer_count_ ? writer_count_() : 0; }
    // History depth (KEEP_LAST), or 0 for KEEP_ALL.
    size_t history_limit() const { return limit_; }

    bool has_message()
    {
#ifdef __linux__
      collect();
#endif
      std::lock_guard<std::mutex> lock(mutex_);
      return head_.has_value();
    }
    bool has_data() { return has_message(); }
    bool take(T &out, MessageInfo &info)
    {
#ifdef __linux__
      collect();
#endif
      std::unique_lock<std::mutex> lock(mutex_);
      if (!head_) return false;
      auto item = pop_locked();
      lock.unlock();
      info = item.second;
      out = *item.first;
      return true;
    }
    bool can_loan_messages() const { return false; }
    template <class Loaned>
    bool take_loaned_message(Loaned &out)
    {
      // The legacy loan exposes mutable access. Never cast away const on a
      // sealed mapping or on a sample shared by another reader.
      auto copy = std::make_shared<T>();
      if (!take(*copy)) return false;
      out.assign_copy(std::move(copy));
      return true;
    }

    bool take(T &out)
    {
      MessageInfo info;
      return take(out, info);
    }

    Sample enqueue(Sample msg, MessageInfo info)
    {
      info.received_timestamp = std::chrono::system_clock::now();
      Sample dropped;
      std::unique_lock<std::mutex> lock(mutex_);
      // A queued local head already has a wakeup. IPC readiness can be
      // consumed by a separate WaitSet, so don't assume it signals local work.
#ifdef __linux__
      const bool notify = info.from_intra_process && (!head_ || !head_->second.from_intra_process);
#endif
      if (!head_ || limit_ == 1)
      {
        if (head_) dropped = std::move(head_->first);
        head_.emplace(std::move(msg), info);
      }
      else
      {
        if (!backlog_) backlog_ = std::make_unique<std::deque<Item>>();
        backlog_->emplace_back(std::move(msg), info);
        if (limit_ && backlog_->size() >= limit_) dropped = pop_locked().first;
      }
      // Wake consumers and run any dropped buffer deleter outside the lock.
      lock.unlock();
#ifdef __linux__
      if (wake_ && notify) wake_->notify();
#endif
      return dropped;
    }

    bool invoke_one() override
    {
#ifdef __linux__
      BufferHandle deferred;
      collect(&deferred);
#endif
      return invoke_queued();
    }

    // LWRCL: the callback group (nullptr: the node's default group) and the mutex that keeps
    // the group's callbacks apart (locked only while a MultiThreadedExecutor or a manually added
    // group makes several threads dispatch; a single dispatching thread needs no lock).
    void lwrcl_set_callback_group(std::shared_ptr<CallbackGroup> group, std::shared_ptr<std::mutex> mutex)
    {
      group_ = std::move(group);
      group_mutex_ = std::move(mutex);
    }

    bool invoke_queued() override
    {
      std::unique_lock<std::mutex> callback_lock;
      if (!detail::acquire_callback(group_.get(), group_mutex_, callback_lock, false)) return false;
      std::unique_lock<std::mutex> lock(mutex_);
      if (!head_) return false;
      auto item = pop_locked();
      const bool more = head_.has_value();
      lock.unlock();
#ifdef __linux__
      if (wake_ && more) wake_->notify();
#else
      (void)more;
#endif
      callback_(std::move(item.first), item.second);
      return true;
    }
  };

  // Explicit contexts isolate graphs. Only weak references cross node boundaries.
  class Context
  {
    using Key = std::pair<std::string, std::type_index>;
    std::mutex mutex_;
    std::multimap<Key, std::weak_ptr<Pending>> readers_;
    uint64_t reader_generation_ = 1;
    std::multimap<Key, std::weak_ptr<IPublisher>> writers_;

  public:
    Context() = default;
#ifdef __linux__
    // Routes are fixed before creating the first endpoint for that topic.
    explicit Context(std::string directory) : domain_(std::make_unique<native::Domain>(std::move(directory))) {}

    void set_route(std::string topic, native::Route route)
    {
      if (topic.empty()) throw std::invalid_argument("Empty topic");
      if (topic.front() != '/') topic.insert(0, "/");
      std::lock_guard<std::mutex> lock(mutex_);
      if (topic.compare(0, 6, "/_rpc/") == 0) throw std::invalid_argument("Reserved RPC topic");
      if (active_.count(topic)) throw std::logic_error("Topic already active");
      if (!domain_ && route != native::Route::Local) throw std::logic_error("No IPC directory");
      routes_[topic] = route;
    }

    native::Route route(const std::string &topic)
    {
      if (!domain_) return native::Route::Local;
      std::lock_guard<std::mutex> lock(mutex_);
      if (topic.compare(0, 6, "/_rpc/") != 0) active_.insert(topic);
      auto it = routes_.find(topic);
      return it == routes_.end() ? native::Route::Auto : it->second;
    }
    const native::Domain *domain() const { return domain_.get(); }

  private:
    std::unique_ptr<native::Domain> domain_;
    std::map<std::string, native::Route> routes_;
    std::set<std::string> active_;
  public:
#endif
    template <class T>
    void announce(const std::string &topic, const std::shared_ptr<IPublisher> &writer)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (auto it = writers_.begin(); it != writers_.end();)
      {
        if (it->second.expired()) it = writers_.erase(it);
        else ++it;
      }
      writers_.emplace(Key{topic, typeid(Subscription<T>)}, writer);
    }

    // The live local publishers of the topic and type.
    template <class T>
    std::vector<std::shared_ptr<IPublisher>> writers(const std::string &topic)
    {
      std::vector<std::shared_ptr<IPublisher>> result;
      std::lock_guard<std::mutex> lock(mutex_);
      auto [it, end] = writers_.equal_range({topic, typeid(Subscription<T>)});
      for (; it != end; ++it)
        if (auto writer = it->second.lock()) result.push_back(std::move(writer));
      return result;
    }

#ifdef __linux__
    template <class T>
    int32_t publisher_count(const std::string &topic, native::PeerCountCache *cache = nullptr)
#else
    template <class T>
    int32_t publisher_count(const std::string &topic)
#endif
    {
      int32_t count = 0;
#ifdef __linux__
      if (route(topic) != native::Route::Local)
      {
        const auto key = "writer:" + native::channel<T>(topic);
        count = static_cast<int32_t>(cache ? domain_->live_peer_count(key, *cache) : domain_->peers(key, true).size());
      }
#endif
      std::lock_guard<std::mutex> lock(mutex_);
      auto [it, end] = writers_.equal_range({topic, typeid(Subscription<T>)});
      for (; it != end; ++it) if (!it->second.expired()) ++count;
      return count;
    }

    template <class T>
    void attach(const std::string &topic, const std::shared_ptr<Subscription<T>> &reader)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      // Also reclaim topics that will never be published again.
      for (auto it = readers_.begin(); it != readers_.end();)
      {
        if (it->second.expired()) it = readers_.erase(it);
        else ++it;
      }
      readers_.emplace(Key{topic, typeid(Subscription<T>)}, reader);
      ++reader_generation_;
    }

    // Only registration changes the order. Teardown is observed by locking
    // the weak pointers. Access to publisher caches uses the graph mutex.
    template <class T>
    struct ReaderCache
    {
      uint64_t generation = 0;
      std::weak_ptr<Subscription<T>> reader;
      std::vector<std::weak_ptr<Subscription<T>>> others;
    };

  private:
    template <class> friend class Publisher;

    template <class T, class Readers>
    void snapshot_readers(const std::string &topic, std::shared_ptr<Subscription<T>> *first,
                          ReaderCache<T> *cache, Readers &result, std::unique_lock<std::mutex> lock = {})
    {
      if (!lock.owns_lock()) lock = std::unique_lock<std::mutex>(mutex_);
      if (cache && first && cache->generation == reader_generation_)
      {
        *first = cache->reader.lock();
        result.reserve(cache->others.size());
        for (const auto &weak : cache->others)
          if (auto reader = weak.lock())
          {
            if (!*first) *first = std::move(reader);
            else result.push_back(std::move(reader));
          }
        // Rebuild after teardown so a formerly large graph does not keep
        // scanning expired entries or allocating space for them.
        if (result.size() != cache->others.size()) cache->generation = 0;
        return;
      }
      auto [it, end] = readers_.equal_range({topic, typeid(Subscription<T>)});
      while (it != end)
      {
        if (auto reader = it->second.lock())
        {
          auto typed = std::static_pointer_cast<Subscription<T>>(reader);
          if (first && !*first) *first = std::move(typed);
          else result.push_back(std::move(typed));
          ++it;
        }
        else it = readers_.erase(it);
      }
      if (cache && first)
      {
        cache->reader = *first;
        cache->others.assign(result.begin(), result.end());
        cache->generation = reader_generation_;
      }
    }

  public:
    template <class T>
    std::vector<std::shared_ptr<Subscription<T>>> readers(
        const std::string &topic, std::shared_ptr<Subscription<T>> *first = nullptr,
        ReaderCache<T> *cache = nullptr)
    {
      std::vector<std::shared_ptr<Subscription<T>>> result;
      snapshot_readers(topic, first, cache, result);
      return result;
    }
  };

  template <class T>
  class Publisher final : public IPublisher
  {
    std::shared_ptr<Context> context_;
    std::string topic_;
    mutable Context::ReaderCache<T> local_;
    mutable std::atomic<uint64_t> sequence_{0};
    // transient_local: the last samples with their original MessageInfo, replayed to
    // transient_local subscriptions created later in this process (not across processes).
    // latch_mutex_ also covers local delivery of such a publisher, so a new subscription gets
    // each sample once and in order: from the replay or live, never both (see replay()).
    size_t latch_depth_ = 0;
    mutable std::mutex latch_mutex_;
    mutable std::deque<std::pair<std::shared_ptr<const T>, MessageInfo>> latched_;
#ifdef __linux__
    native::Route route_;
    const std::string key_ = native::channel<T>(topic_);
    mutable native::PeerCache peers_;
    mutable native::MetadataCache metadata_;
    mutable native::PeerCountCache subscriber_count_;
    std::unique_ptr<native::Receiver> announcement_;
    mutable std::atomic<size_t> dropped_{0};
#endif

  public:
    using SharedPtr = std::shared_ptr<Publisher<T>>;
    Publisher(std::shared_ptr<Context> context, std::string topic)
        : context_(std::move(context)), topic_(std::move(topic))
    {
#ifdef __linux__
      route_ = context_->route(topic_);
      if (route_ != native::Route::Local && !native::has_codec<T>)
        throw std::invalid_argument("IPC publisher requires a native::Codec<T>");
#endif
    }

#ifdef __linux__
    void announce()
    {
      if (route_ != native::Route::Local)
        announcement_ = context_->domain()->listen("writer:" + key_);
    }
    size_t dropped_packets() const { return dropped_.load(); }
#endif

    void publish(std::shared_ptr<const T> msg) const { deliver(std::move(msg), nullptr); }
#ifdef __linux__
    bool can_loan_messages() const { return native::mapped_idl<T>; }
    native::Loan<T> borrow_loaned_message() const
    {
      if constexpr (native::mapped_idl<T>)
        if (route_ == native::Route::Auto || route_ == native::Route::SharedMemory)
          return native::Loan<T>(&context_->domain()->loans);
      return native::Loan<T>();
    }
    void publish(native::Loan<T> &&loan) const
    {
      if constexpr (native::mapped_idl<T>)
      {
        auto buffer = loan.commit();
        deliver(native::mapped_sample<T>(buffer), &buffer);
      }
      else publish(loan.release());
    }
#endif

  private:
    // Keep strong ownership of the entire fan-out during delivery, even
    // when a dropped sample's deleter publishes recursively or removes a node.
    template <class Pointer>
    class FanoutList
    {
      // The first reader is held separately. Up to eight require no heap storage.
      // Leave the inline slots unconstructed on single-reader publishes
      // and when no samples are evicted.
      static constexpr size_t capacity = 7;
      std::optional<std::array<Pointer, capacity>> local_;
      auto &slots()
      {
        return local_ ? *local_ : local_.emplace();
      }
      std::vector<Pointer> heap_;
      size_t count_ = 0;

    public:
      void reserve(size_t n)
      {
        if (n > capacity) heap_.reserve(n);
      }
      void push_back(Pointer value)
      {
        if (count_ < capacity) slots()[count_] = std::move(value);
        else
        {
          if (heap_.empty())
            std::move(local_->begin(), local_->end(), std::back_inserter(heap_));
          heap_.push_back(std::move(value));
        }
        ++count_;
      }
      size_t size() const { return count_; }
      Pointer *begin() { return heap_.empty() ? slots().data() : heap_.data(); }
      Pointer *end() { return begin() + count_; }
    };

    void deliver(std::shared_ptr<const T> msg, const BufferHandle *loan, [[maybe_unused]] T *owned = nullptr) const
    {
      if (!msg) return;
#ifndef __linux__
      (void)loan;
#endif
      MessageInfo info{std::chrono::system_clock::now(), true};
      info.delivery_path = DeliveryPath::InProcess;
      info.sequence_number = ++sequence_;
#ifdef __linux__
      if constexpr (native::has_codec<T>)
      {
        if (route_ != native::Route::Local)
        {
          auto paths = context_->domain()->destinations(key_, peers_);
          if (!paths->empty())
          {
            native::Packet packet;
            native::MetadataCache::Lease lease(metadata_, packet.metadata);
            packet.route = route_;
            packet.reserve = &context_->domain()->loans;
            packet.metadata.reserve(sizeof(uint32_t) + key_.size() + sizeof(int64_t) + sizeof(uint64_t) + 1);
            packet.put(key_);
            packet.put<int64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                info.source_timestamp.time_since_epoch()).count());
            packet.put(info.sequence_number);
            bool direct = loan && route_ != native::Route::Datagram;
            if (direct)
            {
              packet.payload = *loan;
              packet.refill_size = loan->size();
            }
#ifdef LWRCL_NATIVE_RUNTIME
            // Only the top-level message may use the existing mapped loan format.
            if constexpr (native::can_encode_mapped<T> && sizeof(T) > native::inline_payload_limit)
              if (!direct && route_ != native::Route::Datagram)
              {
                if constexpr (native::can_encode_owned<T>)
                  direct = owned ? native::Codec<T>::encode_owned(packet, *owned)
                                 : native::Codec<T>::encode_mapped(packet, *msg);
                else direct = native::Codec<T>::encode_mapped(packet, *msg);
              }
#endif
            packet.put<uint8_t>(direct);
            if (!direct) native::Codec<T>::encode(packet, *msg);
            const auto dropped = context_->domain()->send(packet, *paths, route_);
            if (dropped) dropped_.fetch_add(dropped, std::memory_order_relaxed);
            // Keep page allocation off the path to sealing. A loan that is
            // abandoned, stays local or reaches no peer needs no replacement.
            if (packet.refill_size && dropped < paths->size())
              context_->domain()->loans.refill(packet.refill_size);
          }
        }
      }
#endif
      // Avoid building either fan-out buffer for a stable volatile reader.
      // Keep the same graph lock on a cache miss to avoid a second lookup.
      std::unique_lock<std::mutex> graph;
      if (!latch_depth_)
      {
        graph = std::unique_lock<std::mutex>(context_->mutex_);
        if (local_.generation == context_->reader_generation_ && local_.others.empty())
        {
          auto reader = local_.reader.lock();
          graph.unlock();
          if (reader) reader->enqueue(std::move(msg), info);
          return;
        }
      }
      std::shared_ptr<Subscription<T>> first;
      FanoutList<std::shared_ptr<Subscription<T>>> others;
      // Even volatile samples can have a deleter that publishes again.
      // Finish every enqueue before releasing the dropped samples and keep
      // their destructors outside the optional latch lock.
      std::shared_ptr<const T> replaced, expired;
      FanoutList<std::shared_ptr<const T>> dropped;
      std::unique_lock<std::mutex> latch(latch_mutex_, std::defer_lock);
      if (latch_depth_) latch.lock();
      context_->snapshot_readers(topic_, &first, &local_, others, std::move(graph));
      if (latch_depth_) dropped.reserve(others.size());
      if (first) replaced = first->enqueue(msg, info);
      for (auto &reader : others)
        if (auto sample = reader->enqueue(msg, info)) dropped.push_back(std::move(sample));
      if (!latch_depth_) return;
      latched_.emplace_back(std::move(msg), info);
      if (latched_.size() > latch_depth_)
      {
        expired = std::move(latched_.front().first);
        latched_.pop_front();
      }
    }

  public:
    // KEEP_ALL keeps this many samples for late joiners (DDS bounds it by resource limits).
    static constexpr size_t keep_all_latch_depth = 100;
    void set_transient_local(size_t depth) { latch_depth_ = depth; }
    bool transient_local() const { return latch_depth_ != 0; }
    std::mutex &latch_mutex() const { return latch_mutex_; }
    // Enqueues the kept samples, oldest first, with their original MessageInfo (at most the
    // reader's depth, as DDS delivers). The caller holds latch_mutex() from before the reader
    // is attached until after this returns, so no live sample is delivered in between.
    void replay_locked(Subscription<T> &reader) const
    {
      const size_t limit = reader.history_limit();
      const size_t skip = limit && latched_.size() > limit ? latched_.size() - limit : 0;
      for (size_t i = skip; i < latched_.size(); ++i) reader.enqueue(latched_[i].first, latched_[i].second);
    }

  public:
    void publish(const T &msg) const { publish(std::make_shared<const T>(msg)); }
    // rclcpp: a CDR sample of T (encapsulation header + payload); delivered as the decoded T.
    template <class U = T, std::enable_if_t<!std::is_same<U, SerializedMessage>::value, int> = 0>
    void publish(const SerializedMessage &serialized) const
    {
      auto msg = std::make_shared<U>();
      Serialization<U>::deserialize_message(&serialized, msg.get());
      publish(std::shared_ptr<const T>(std::move(msg)));
    }
    void publish(std::unique_ptr<T> msg) const
    {
      auto *owned = msg.get();
      deliver(std::shared_ptr<const T>(std::move(msg)), nullptr, owned);
    }
    int32_t get_subscriber_count() const override
    {
      std::shared_ptr<Subscription<T>> first;
      FanoutList<std::shared_ptr<Subscription<T>>> others;
      context_->snapshot_readers(topic_, &first, &local_, others);
      size_t count = others.size() + (first ? 1 : 0);
#ifdef __linux__
      if (route_ != native::Route::Local)
        count += context_->domain()->live_peer_count(key_, subscriber_count_);
#endif
      return static_cast<int32_t>(count);
    }
    int32_t get_subscription_count() const { return get_subscriber_count(); }
    const std::string &get_topic_name() const { return topic_; }
  };

  class Node : public core::NodeTopics<Node, Publisher, Subscription>
  {
    friend class core::NodeTopics<Node, Publisher, Subscription>;
    std::shared_ptr<Context> context_;
#ifdef __linux__
    std::shared_ptr<native::WaitSet> wait_ = std::make_shared<native::WaitSet>();
#endif
    std::mutex entity_list_mutex_;
    std::forward_list<std::shared_ptr<IPublisher>> publisher_list_;
    std::forward_list<std::shared_ptr<Pending>> subscription_list_;
    std::atomic<size_t> entity_generation_{0};
    std::shared_ptr<std::atomic<size_t>> next_reader_ = std::make_shared<std::atomic<size_t>>(0);
    using Readers = std::vector<Pending::SharedPtr>;
    std::shared_ptr<const Readers> dispatch_readers_;
    size_t dispatch_generation_ = 0;

    // Reuse the immutable snapshot until registration changes. A callback
    // may register or remove a reader while a previous snapshot is in use.
    std::shared_ptr<const Readers> dispatch_readers_locked()
    {
      if (subscription_list_.empty()) return {};
      const auto generation = entity_generation_.load(std::memory_order_relaxed);
      if (!dispatch_readers_ || generation != dispatch_generation_)
      {
        dispatch_readers_ = std::make_shared<Readers>(subscription_list_.begin(), subscription_list_.end());
        dispatch_generation_ = generation;
      }
      return dispatch_readers_;
    }

    std::string resolve_topic_name(const std::string &topic) const
    {
      if (topic.empty()) throw std::invalid_argument("Empty topic");
      return topic.front() == '/' ? topic : "/" + topic;
    }

    template <class T>
    auto make_transport_publisher(const std::string &topic, const QoS &qos)
    {
      auto pub = std::make_shared<Publisher<T>>(context_, topic);
      if (qos.durability() == QoS::DurabilityPolicy::TRANSIENT_LOCAL)
        pub->set_transient_local(qos.history() == QoS::HistoryPolicy::KEEP_ALL
                                     ? Publisher<T>::keep_all_latch_depth
                                     : std::max<size_t>(1, qos.get_depth()));
#ifdef __linux__
      pub->announce();
#endif
      context_->announce<T>(topic, pub);
      return pub;
    }

    template <class T, class Callback>
    auto make_transport_subscription(const std::string &topic, const QoS &qos, Callback &&callback)
    {
      auto reader = std::make_shared<Subscription<T>>(qos, std::forward<Callback>(callback));
#ifdef __linux__
      auto domain = context_->route(topic) == native::Route::Local ? nullptr : context_->domain();
      reader->connect(wait_, domain, topic);
      reader->set_discovery(topic, [graph = context_, topic, cache = std::make_shared<native::PeerCountCache>()] {
        return graph->publisher_count<T>(topic, cache.get());
      });
#else
      reader->set_discovery(topic, [graph = context_, topic] { return graph->publisher_count<T>(topic); });
#endif
      if (qos.durability() != QoS::DurabilityPolicy::TRANSIENT_LOCAL)
      {
        context_->attach(topic, reader);
        return reader;
      }
      // Hold every transient_local writer's latch (in address order) across replay and attach:
      // a sample published before is replayed, one published after is delivered live.
      std::vector<std::shared_ptr<Publisher<T>>> writers;
      for (const auto &writer : context_->writers<T>(topic))
      {
        auto typed = std::static_pointer_cast<Publisher<T>>(writer);
        if (typed->transient_local()) writers.push_back(std::move(typed));
      }
      std::sort(writers.begin(), writers.end());
      std::vector<std::unique_lock<std::mutex>> latches;
      latches.reserve(writers.size());
      for (const auto &writer : writers) latches.emplace_back(writer->latch_mutex());
      for (const auto &writer : writers) writer->replay_locked(*reader);
      context_->attach(topic, reader);
      return reader;
    }

    void notify_spin_wakeup() {} // spin_some is non-blocking.

  public:
    explicit Node(std::shared_ptr<Context> context) : context_(std::move(context))
    {
      if (!context_) throw std::invalid_argument("Missing in-process context");
    }

    template <class T, class Callback>
    auto create_subscription(const std::string &topic, const QoS &qos, Callback &&callback,
                             const std::shared_ptr<CallbackGroup> &group = nullptr,
                             const std::shared_ptr<std::mutex> &group_mutex = nullptr)
    {
      auto reader = register_subscription<T>(topic, qos, std::forward<Callback>(callback), group, group_mutex,
                                             group || group_mutex);
#ifdef __linux__
      reader->rearm_after_registration();
#endif
      return reader;
    }

    template <class T, class Callback>
    auto create_subscription(const std::string &topic, size_t depth, Callback &&callback,
                             const std::shared_ptr<CallbackGroup> &group = nullptr,
                             const std::shared_ptr<std::mutex> &group_mutex = nullptr)
    {
      // This direct in-process overload accepts a concrete queue size, not an RMW policy.
      if (!depth) throw std::invalid_argument("KEEP_LAST requires a positive depth");
      return create_subscription<T>(topic, QoS(depth), std::forward<Callback>(callback), group, group_mutex);
    }

#ifdef __linux__
    const native::WaitSet &wait_set() const { return *wait_; }
#endif

    // RPC handles keep these entities alive across removal, so no user
    // destructor runs under the list lock. Existing dispatch snapshots may finish.
    void remove_rpc_entities(const Pending::SharedPtr &reader, const IPublisher::SharedPtr &writer = {})
    {
      std::lock_guard<std::mutex> lock(entity_list_mutex_);
      subscription_list_.remove(reader);
      dispatch_readers_.reset();
      if (writer) publisher_list_.remove(writer);
      entity_generation_.fetch_add(1, std::memory_order_acq_rel);
    }

    // One callback across the whole node. Re-arm the shared eventfd after
    // partial dispatch so an unvisited local reader can still wake a waiter.
    bool spin_one()
    {
      // A callback can release the last owner of this node. Keep every
      // object needed after invocation alive independently of the node.
      const auto cursor = next_reader_;
#ifdef __linux__
      const auto wait = wait_;
      // Drain before taking the snapshot so a concurrent registration
      // cannot lose its wakeup.
      wait->drain();
#endif
      std::unique_lock<std::mutex> lock(entity_list_mutex_);
      const auto snapshot = dispatch_readers_locked();
      lock.unlock();
      if (!snapshot) return false;
      const auto &readers = *snapshot;
      return core::dispatch_one(*cursor, readers.size(), [&](size_t index) {
#ifdef __linux__
        bool ran;
        try
        {
          ran = readers[index]->invoke_one();
        }
        catch (...)
        {
          wait->notify();
          throw;
        }
        // invoke_one() re-arms its own backlog. Other readers with
        // local data depend on the notification drained above.
        if (ran)
        {
          for (const auto &other : readers)
          {
            if (other != readers[index] && other->has_queued())
            {
              wait->notify();
              break;
            }
          }
        }
        return ran;
#else
        return readers[index]->invoke_one();
#endif
      });
    }

    // One sample per subscription per pass. Call from a single executor thread.
    size_t spin_some() { return dispatch(false); }

    size_t dispatch(bool wake_only, [[maybe_unused]] bool drain = true)
    {
#ifdef __linux__
      if (drain) wait_->drain();
#endif
      std::unique_lock<std::mutex> lock(entity_list_mutex_);
      if (subscription_list_.empty()) return 0;
      if (std::next(subscription_list_.begin()) == subscription_list_.end())
      {
        const auto only = subscription_list_.front();
        lock.unlock();
        return wake_only ? only->invoke_queued() : only->invoke_one();
      }
      const auto readers = dispatch_readers_locked();
      lock.unlock();
      size_t count = 0;
      for (const auto &reader : *readers)
        count += wake_only ? reader->invoke_queued() : reader->invoke_one();
      return count;
    }
  };
} // namespace lwrcl::inprocess
