// Linux same-host delivery benchmark. One source for lwrcl, Native and ROS 2.
// The driver joins send/receive times by sequence number after the timed window.
#include "rclcpp/rclcpp.hpp"
#ifdef BENCH_FIXED
#include "fixedsized_msgs/msg/fixed_image_vga_mono8.hpp"
#else
#include "sensor_msgs/msg/image.hpp"
#endif
#include "std_msgs/msg/string.hpp"
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <ctime>
#include <system_error>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using String = std_msgs::msg::String;
#ifdef BENCH_FIXED
using Image = fixedsized_msgs::msg::FixedImageVgaMono8;
#else
using Image = sensor_msgs::msg::Image;
#endif

static int64_t now_ns()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        Clock::now().time_since_epoch()).count();
}

// Use the same monotonic epoch as the Python driver. Interrupted sleeps retry
// the original deadline, so signal handling does not extend the period.
static int wait_until_ns(int64_t due)
{
    const timespec target{static_cast<time_t>(due / 1000000000),
                          static_cast<long>(due % 1000000000)};
    int error;
    do {
        error = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &target, nullptr);
    } while (error == EINTR);
    return error;
}

static void prepare(String &msg) { msg.data.assign(64, 'x'); }
static void prepare(Image &msg)
{
    msg.width = msg.step = 640;
    msg.height = 480;
#ifdef BENCH_FIXED
    msg.encoding.size = 5;
    std::copy_n("mono8", 5, msg.encoding.data.begin());
    std::fill(msg.data.begin(), msg.data.end(), 'x');
#else
    msg.encoding = "mono8";
    msg.data.assign(640 * 480, 'x');
#endif
}

struct Event {
    uint32_t seq;
    int64_t ns;
    const char *path;
};

template<class T>
int measure(const std::string &role, const std::string &topic, int count, int hz,
            const std::string &output)
{
    const bool tx = role == "both" || role == "tx";
    const bool rx = role == "both" || role == "rx";
    if ((!tx && !rx) || count < 1 || hz < 1) throw std::invalid_argument("Invalid benchmark arguments");
    std::vector<Event> sent, received;
#ifdef BENCH_FIXED
    sent.reserve(2 * static_cast<size_t>(count));  // preparation and publish timestamps
#else
    sent.reserve(count);
#endif
    received.reserve(count);
    auto node = rclcpp::Node::make_shared("delivery_" + role);
    auto qos = rclcpp::QoS(10).best_effort();
    std::shared_ptr<rclcpp::Publisher<T>> pub;
    std::shared_ptr<rclcpp::Subscription<T>> sub;
    if (tx) pub = node->template create_publisher<T>(topic, qos);
    if (rx) {
        auto record = [&](const T &msg, int64_t ns, const char *path) {
            const auto &data = msg.data;
            const size_t size = std::is_same_v<T, String> ? 64 : 640 * 480;
            if (data.size() != size || data.back() != 'x') throw std::runtime_error("Bad payload");
            uint32_t seq = 0;
            for (size_t i = 0; i < 8; ++i) {
                if (data[i] < '0' || data[i] > '9') throw std::runtime_error("Bad sequence");
                seq = seq * 10 + (data[i] - '0');
            }
            received.push_back({seq, ns, path});
        };
#ifdef LWRCL_NATIVE_IPC
        sub = node->template create_subscription<T>(topic, qos,
            [record](std::shared_ptr<const T> msg, const rclcpp::MessageInfo &info) {
                auto ns = now_ns();
                using Path = lwrcl::DeliveryPath;
                switch (info.delivery_path) {
                    case Path::InProcess: record(*msg, ns, "local"); break;
                    case Path::Uds: record(*msg, ns, "uds"); break;
                    case Path::SharedMemory: record(*msg, ns, "shm"); break;
                    default: throw std::runtime_error("Unexpected Native path");
                }
            });
#else
        sub = node->template create_subscription<T>(topic, qos,
            [record](std::shared_ptr<const T> msg) { record(*msg, now_ns(), "middleware"); });
#endif
    }

    // Run the receiver independently of the open-loop producer. The sender
    // never waits for an acknowledgement or a specific number of replies.
    std::thread spinner;
    if (rx) spinner = std::thread([node] { rclcpp::spin(node); });
    if (tx) {
        const auto deadline = Clock::now() + 15s;
        while (pub->get_subscription_count() == 0 && Clock::now() < deadline)
            std::this_thread::sleep_for(10ms);
        if (pub->get_subscription_count() != 1) {
            std::cerr << "Expected exactly one matching reader\n";
            rclcpp::shutdown();
            if (spinner.joinable()) spinner.join();
            return 2;
        }
    }
    std::ofstream(output + ".ready").put('1');
    int64_t start;
    if (std::cin >> start) {
        if (tx) {
            const auto due = [=](int slot) { return start + int64_t(slot) * 1000000000 / hz; };
            int i = 0;
            // A single overrun can expire several slots. Attribute them all
            // to the phase in which we first observed the missed deadlines.
            const auto skip_expired = [&](int64_t observed, const char *phase) {
                do {
                    sent.push_back({static_cast<uint32_t>(i++), observed, phase});
                } while (i < count && observed >= due(i + 1));
            };
            while (i < count) {
                const auto target = due(i);
                const auto next = due(i + 1);
                auto available = now_ns();
                if (available >= next) {
                    skip_expired(available, "missed_busy");
                    continue;
                }
                if (available < target) {
                    if (const int error = wait_until_ns(target)) {
                        std::cerr << "clock_nanosleep: " << std::generic_category().message(error) << '\n';
                        rclcpp::shutdown();
                        if (spinner.joinable()) spinner.join();
                        return 2;
                    }
                    available = now_ns();
                    if (available >= next) {
                        skip_expired(available, "missed_wake");
                        continue;
                    }
                }
#ifdef BENCH_LOAN
                if (!pub->can_loan_messages()) throw std::runtime_error("Loan unavailable");
                auto msg = pub->borrow_loaned_message();
                prepare(msg.get());
#else
                auto msg = std::make_unique<T>();
                prepare(*msg);
#endif
                int value = i;
                for (int j = 7; j >= 0; --j) {
                    msg->data[j] = '0' + value % 10;
                    value /= 10;
                }
                const auto publish_time = now_ns();
                if (publish_time >= next) {
                    skip_expired(publish_time, "missed_prepare");
                    continue;
                }
                pub->publish(std::move(msg));
#ifdef BENCH_FIXED
                // Fixed-image latency includes borrowing/allocation and filling.
                sent.push_back({static_cast<uint32_t>(i), available, "tx"});
                sent.push_back({static_cast<uint32_t>(i), publish_time, "publish"});
#else
                sent.push_back({static_cast<uint32_t>(i), publish_time, "tx"});
#endif
                ++i;
            }
        }
        std::string stop;
        std::cin >> stop;
    }
    rclcpp::shutdown();
    if (spinner.joinable()) spinner.join();
    std::ofstream out(output);
    for (auto &events : {&sent, &received})
        for (const auto &e : *events) out << e.seq << ',' << e.ns << ',' << e.path << '\n';
    out.close();
    return out ? 0 : 3;
}

int main(int argc, char **argv)
{
    if (argc != 7) return 2;
    rclcpp::init(0, nullptr);
#ifdef BENCH_FIXED
    auto run = measure<Image>;
#else
    auto run = std::string(argv[2]) == "image" ? measure<Image> : measure<String>;
#endif
    return run(argv[1], argv[3], std::stoi(argv[4]), std::stoi(argv[5]), argv[6]);
}
