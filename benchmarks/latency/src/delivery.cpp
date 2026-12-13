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
#include <chrono>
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
    sent.reserve(count);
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
            for (int i = 0; i < count; ++i) {
                int64_t due = start + int64_t(i) * 1000000000 / hz;
                int64_t next = start + int64_t(i + 1) * 1000000000 / hz;
                std::this_thread::sleep_until(Clock::time_point(std::chrono::nanoseconds(due)));
                if (now_ns() >= next) continue;
#ifdef BENCH_FIXED
                // Include borrow/allocation and filling in this separate comparison.
                auto stamp = now_ns();
#endif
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
#ifdef BENCH_FIXED
                if (now_ns() >= next) continue;
#else
                auto stamp = now_ns();
                if (stamp >= next) continue;
#endif
                pub->publish(std::move(msg));
                sent.push_back({static_cast<uint32_t>(i), stamp, "tx"});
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
