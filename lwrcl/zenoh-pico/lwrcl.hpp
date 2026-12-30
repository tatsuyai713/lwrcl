#pragma once
#include <algorithm>
#include <forward_list>
#include <iostream>
#include <vector>
#include <org/eclipse/cyclonedds/core/cdr/basic_cdr_ser.hpp>
#include "core/node_topics.hpp"
#include "logger.hpp"
#include "rate.hpp"
#include "timer.hpp"
#include "transport.h"

namespace lwrcl {
class Node;
namespace executors { class SingleThreadedExecutor; }
void init(int, char **);
bool ok();
void shutdown();
void sleep_for(const Duration &);
void spin(std::shared_ptr<Node>);
void spin_some(std::shared_ptr<Node>);

namespace pico {
namespace cdr = org::eclipse::cyclonedds::core::cdr;
struct Session {
    ~Session() { pico_close(); }
};
struct Endpoint {
    std::shared_ptr<Session> session;
    std::unique_ptr<pico_endpoint, decltype(&pico_drop)> handle;
    explicit Endpoint(pico_endpoint *ep);
};
// Only the single-threaded executor and application use this CDR workspace.
extern uint8_t *const frame;
extern size_t dirty_bytes;
struct Receiver {
    virtual bool poll() = 0;
    virtual ~Receiver() = default;
};
}

template<class T>
class Publisher : public pico::Endpoint {
public:
    using SharedPtr = std::shared_ptr<Publisher>;
    using Endpoint::Endpoint;
    size_t get_subscription_count() const { return pico_matches(handle.get()); }
    void publish(const T &msg) {
        using namespace pico;
        // Storage starts zeroed. Clear the previous write footprint
        // so CDR padding never exposes old data, including after failures.
        std::memset(frame, 0, dirty_bytes);
        dirty_bytes = MAX_FRAME;
        frame[1] = 1;
        cdr::basic_cdr_stream stream(cdr::endianness::little_endian);
        stream.set_buffer(frame + 4, MAX_FRAME - 4);
        if (!write(stream, msg, cdr::key_mode::not_key) || stream.position() > MAX_FRAME - 4) {
            log(ERROR, "publish failed");
            return;
        }
        dirty_bytes = stream.position() + 4;
        if (pico_publish(handle.get(), frame, dirty_bytes) < 0) log(ERROR, "publish failed");
    }
    void publish(const std::shared_ptr<T> &msg) { if (msg) publish(*msg); }
    void publish(std::unique_ptr<T> msg) { if (msg) publish(*msg); }
};

template<class T>
class Subscription : public pico::Endpoint, public pico::Receiver {
    std::function<void(std::shared_ptr<T>)> callback_;
public:
    using SharedPtr = std::shared_ptr<Subscription>;
    Subscription(pico_endpoint *ep, std::function<void(std::shared_ptr<T>)> cb)
        : Endpoint(ep), callback_(std::move(cb)) {}
    size_t get_publisher_count() const { return pico_matches(handle.get()); }
    bool poll() override {
        using namespace pico;
        int more = 0;
        std::shared_ptr<T> msg;
        {
            // Decode in place. Release the frame before calling application
            // code, including a callback that publishes or spins recursively.
            uint8_t *data;
            size_t n;
            std::unique_ptr<pico_frame, decltype(&pico_release_frame)> sample(
                pico_take_frame(handle.get(), &data, &n, &more), pico_release_frame);
            if (!sample || n <= 4 || data[0] || data[1] > 1) return more;
            cdr::basic_cdr_stream stream(data[1] ? cdr::endianness::little_endian
                                                 : cdr::endianness::big_endian);
            stream.set_buffer(data + 4, n - 4);
            msg = std::make_shared<T>();
            if (!read(stream, *msg, cdr::key_mode::not_key)) return more;
        }
        callback_(std::move(msg));
        return more;
    }
};

class Node : public std::enable_shared_from_this<Node>,
             public core::MiddlewareTopics<Node, Publisher, Subscription> {
public:
    using SharedPtr = std::shared_ptr<Node>;
    explicit Node(std::string name, std::string ns = "/");
    virtual ~Node() = default;
    template<class... Args> static SharedPtr make_shared(Args&&... args) {
        return std::make_shared<Node>(std::forward<Args>(args)...);
    }
    // As rclcpp: C strings that stay valid for the life of the node.
    const char *get_name() const { return name_.c_str(); }
    const char *get_namespace() const { return ns_.c_str(); }
    const char *get_fully_qualified_name() const { return fqn_.c_str(); }
    Logger get_logger() const { return Logger(detail::node_logger_name(ns_, name_)); }
    Clock::SharedPtr get_clock() const { return clock_; }
    Time now() const { return clock_->now(); }
    // Pico runs every callback serially on its sole executor.
    CallbackGroup::SharedPtr lwrcl_entity_group(const CallbackGroup::SharedPtr &) const { return {}; }
    template<class Rep, class Period, class Callback>
    TimerBase::SharedPtr create_wall_timer(std::chrono::duration<Rep,Period> period, Callback cb) {
        auto timer = std::make_shared<TimerBase>(Duration(period), std::move(cb), nullptr,
                                                 Clock::ClockType::STEADY_TIME);
        timers_.push_front(timer);
        return timer;
    }
private:
    friend class core::NodeTopics<Node, Publisher, Subscription>;
    friend void spin_some(std::shared_ptr<Node>);
    friend class executors::SingleThreadedExecutor;
    bool poll_once();
    unsigned id_;
    std::string name_, ns_, fqn_;
    pico::Endpoint token_;
    Clock::SharedPtr clock_ = std::make_shared<Clock>();
    TimerMutex entity_list_mutex_;
    std::atomic<unsigned> entity_generation_{0};
    std::forward_list<std::shared_ptr<pico::Endpoint>> publisher_list_;
    std::forward_list<std::shared_ptr<pico::Receiver>> subscription_list_;
    std::forward_list<TimerBase::SharedPtr> timers_;
    void notify_spin_wakeup() {}
    std::string resolve_topic_name(const std::string &) const;
    pico_endpoint *declare(const std::string &, const char *, const QoS &, bool);
    template<class T>
    auto make_transport_publisher(const std::string &topic, const QoS &qos) {
        return std::make_shared<Publisher<T>>(declare(topic, T::lwrcl_type_key, qos, false));
    }
    template<class T>
    auto make_transport_subscription(const std::string &topic, const QoS &qos,
                                     std::function<void(std::shared_ptr<T>)> cb) {
        return std::make_shared<Subscription<T>>(declare(topic, T::lwrcl_type_key, qos, true),
                                                  std::move(cb));
    }
};

namespace executors {
class SingleThreadedExecutor {
    std::vector<Node::SharedPtr> nodes_;
    std::atomic<bool> canceled_{false};
public:
    void add_node(Node::SharedPtr node) { nodes_.push_back(std::move(node)); }
    void cancel() { canceled_ = true; }
    void spin_some() { for (auto &node : nodes_) lwrcl::spin_some(node); }
    void spin();
};
}
}
