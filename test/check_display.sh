#!/usr/bin/env bash
# Standalone tests without DDS, OpenCV or generated messages.
set -euo pipefail
cd "$(dirname "$0")/.."
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
cat > "$work/display.cpp" <<'CPP'
#include <cassert>
#include <vector>
#include "rclcpp/logging.hpp"
#include "image_layout.hpp"

namespace lwrcl { bool ok() { return true; } }

struct LogOnExit {
  ~LogOnExit() { lwrcl::log(lwrcl::INFO, "exit"); }
} log_on_exit;

int main() {
  lwrcl::log(lwrcl::DEBUG, "filtered");
  struct Image {
    uint32_t width, height, step;
    std::vector<uint8_t> data;
  };
  Image padded{3, 2, 12, std::vector<uint8_t>(24)};
  assert(image_example::valid_layout(padded, 3));
  padded.data.pop_back();
  assert(!image_example::valid_layout(padded, 3));
  padded.step = 8;
  assert(!image_example::valid_layout(padded, 3));
  padded.height = 0;
  assert(!image_example::valid_layout(padded, 3));
  assert(!image_example::valid_layout(Image{UINT32_MAX, 2, 4, std::vector<uint8_t>(8)}, 1));

  std::atomic<int64_t> last{INT64_MIN + 1};
  assert(rclcpp::detail::should_log_throttled(last, INT64_MAX, 1000));
  assert(!rclcpp::detail::should_log_throttled(last, INT64_MAX, INT64_MAX));
  rclcpp::Clock clock(rclcpp::ClockType::ROS_TIME);
  clock.enable_ros_time_override();
  clock.set_ros_time_override(rclcpp::Time(42, rclcpp::ClockType::ROS_TIME));
  assert(rclcpp::detail::clock_now_ns(&clock) == 42);
  auto shared = std::make_shared<const rclcpp::Clock>(clock);
  assert(rclcpp::detail::clock_now_ns(shared) == 42);
  RCLCPP_INFO(rclcpp::get_logger("display"), "frame %d\n", 42);
}
CPP
"${CXX:-c++}" -std=c++17 -pthread -Ilwrcl/common/include -Iapps/common "$work/display.cpp" \
    lwrcl/common/src/common_runtime.cpp lwrcl/common/src/clock_override.cpp -o "$work/display"
export LWRCL_LOG_LEVEL=info
unset RCUTILS_LOGGING_USE_STDOUT RCUTILS_COLORIZED_OUTPUT
"$work/display" > "$work/log"
grep -Eq '^\[INFO\] \[.*\] \[display\]: frame 42$' "$work/log"
grep -Eq '^\[INFO\] \[.*\]: exit$' "$work/log"
[[ $(wc -l < "$work/log") -eq 2 ]]
RCUTILS_LOGGING_USE_STDOUT=0 RCUTILS_COLORIZED_OUTPUT=1 "$work/display" > "$work/out" 2> "$work/err"
[[ ! -s "$work/out" ]]
grep -Fq $'\033[0;37m[INFO]\033[0m' "$work/err"
echo "Display checks passed"
