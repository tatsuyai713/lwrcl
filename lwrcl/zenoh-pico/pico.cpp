#include "lwrcl.hpp"
#include <cstdarg>
#include <ctime>
#include <unistd.h>

namespace lwrcl {
#include "time_duration.inc"

namespace pico {
alignas(8) static uint8_t storage[MAX_FRAME + 4];
uint8_t *const frame = storage + 4;
size_t dirty_bytes = 0;
static std::shared_ptr<Session> active;
static unsigned node_id;
Endpoint::Endpoint(pico_endpoint *ep) : session(active), handle(ep, pico_drop) {
    if (!ep) {
        log(ERROR, "Zenoh declaration failed");
        shutdown();
    }
}
}

void init(int, char **) {
    if (ok()) return;
    int rc = pico_open();
#ifdef __ZEPHYR__
    // The PHY may still be negotiating when a static IPv4 address is ready.
    for (int attempt = 0; rc && attempt < 10; ++attempt) {
        log(WARN, "Zenoh open failed (%d), retrying", rc);
        sleep(1);
        rc = pico_open();
    }
#endif
    if (rc) {
        log(ERROR, "Zenoh open failed (%d)", rc);
        return;
    }
    pico::active = std::make_shared<pico::Session>();
}
bool ok() { return bool(pico::active); }
void shutdown() { pico::active.reset(); }

static std::string normalize(std::string ns) {
    if (ns.empty() || ns.front() != '/') ns.insert(0, "/");
    while (ns.size() > 1 && ns.back() == '/') ns.pop_back();
    return ns;
}

Node::Node(std::string name, std::string ns)
    : id_(++pico::node_id), name_(std::move(name)), ns_(normalize(std::move(ns))),
      fqn_(ns_ == "/" ? "/" + name_ : ns_ + "/" + name_),
      token_(ok() ? pico_declare(id_, name_.c_str(), ns_.c_str(), nullptr, nullptr, 0, 0, 0)
                  : nullptr) {}

std::string Node::resolve_topic_name(const std::string &topic) const {
    if (!topic.empty() && topic.front() == '/') return topic;
    if (topic.rfind("~/", 0) == 0) return fqn_ + topic.substr(1);
    return ns_ == "/" ? "/" + topic : ns_ + "/" + topic;
}

pico_endpoint *Node::declare(const std::string &topic, const char *type, const QoS &qos, bool sub) {
    if (!ok() || qos.get_history() != QoS::HistoryPolicy::KEEP_LAST ||
        qos.get_durability() != QoS::DurabilityPolicy::VOLATILE) return nullptr;
    return pico_declare(id_, name_.c_str(), ns_.c_str(), topic.c_str(), type,
                        qos.get_depth(), sub, qos.get_reliability() == QoS::ReliabilityPolicy::BEST_EFFORT);
}

bool Node::poll_once() {
    bool more = false;
    for (auto &sub : subscription_list_) if (ok()) more |= sub->poll();
    for (auto &timer : timers_) if (ok()) timer->execute_if_ready();
    return more;
}
void spin_some(Node::SharedPtr node) { node->poll_once(); }
void executors::SingleThreadedExecutor::spin() {
    canceled_ = false;
    while (ok() && !canceled_) {
        // Drain bursts round-robin without sleeping between queued messages.
        // Bound each burst so the Zephyr network task still gets CPU time.
        for (unsigned pass = 0; pass < 8; ++pass) {
            bool more = false;
            for (auto &node : nodes_) more |= node->poll_once();
            if (!more || !ok() || canceled_) break;
        }
        if (ok() && !canceled_) usleep(1000);
    }
}
void spin(Node::SharedPtr node) {
    executors::SingleThreadedExecutor exec;
    exec.add_node(std::move(node));
    exec.spin();
}

Clock::Clock(ClockType type) : type_(type) {}
Clock::ClockType Clock::get_clock_type() const { return type_; }
Time Clock::now() const {
    timespec ts{};
    clock_gettime(type_ == ClockType::STEADY_TIME ? CLOCK_MONOTONIC : CLOCK_REALTIME, &ts);
    return Time(int64_t(ts.tv_sec) * 1000000000 + ts.tv_nsec, type_);
}
void sleep_for(const Duration &duration) {
    auto ns = duration.nanoseconds();
    if (ns <= 0) return;
    timespec ts{static_cast<time_t>(ns / 1000000000), static_cast<long>(ns % 1000000000)};
    nanosleep(&ts, nullptr);
}
bool Clock::sleep_until(const Time &until) { return sleep_for(until - now()); }
bool Clock::sleep_for(const Duration &rel) { lwrcl::sleep_for(rel); return true; }
bool Clock::ros_time_is_active() const { return false; }
bool Clock::started() const { return true; }

static Duration checked_rate_period(const Duration &period) {
    return period.nanoseconds() > 0 ? period : Duration(1);
}
static Duration period_from_rate_hz(double hz) {
    return Duration::from_seconds(std::isfinite(hz) && hz > 0 ? 1.0 / hz : 0.0);
}
static bool sleep_interruptible(int64_t ns) {
    while (ok() && ns > 0) {
        const auto slice = std::min<int64_t>(ns, 10000000);
        sleep_for(Duration(slice));
        ns -= slice;
    }
    return ok();
}
#include "rate.inc"

void Logger::log(LogLevel level, const char *format, ...) const {
    if (!is_enabled_for(level)) return;
    std::printf("[%s] ", get_name());
    va_list args;
    va_start(args, format);
    std::vprintf(format, args);
    va_end(args);
    std::puts("");
}
void log(LogLevel level, const char *format, ...) {
    if (!Logger("").is_enabled_for(level)) return;
    va_list args;
    va_start(args, format);
    std::vprintf(format, args);
    va_end(args);
    std::puts("");
}
}
