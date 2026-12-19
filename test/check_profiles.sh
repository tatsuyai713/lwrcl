#!/usr/bin/env bash
# Exercise the installed API and the source selection with Fast DDS prerequisites.
set -euo pipefail
cd "$(dirname "$0")/.."
scratch=$(mktemp -d)
trap 'rm -rf "$scratch"' EXIT
dds=${DDS_PREFIX:-/opt/fast-dds}
types=${LWRCL_PREFIX:-/opt/fast-dds-libs}
export LD_LIBRARY_PATH="$dds/lib:$types/lib:${LD_LIBRARY_PATH:-}"
if ./build_lwrcl.sh fastdds --profile unknown; then exit 1; fi

cat >"$scratch/check.cpp" <<'CPP'
#include <rclcpp/rclcpp.hpp>
#include <cassert>
#include <stdexcept>

int main() {
  static_assert(LWRCL_HAS_MULTI_EXECUTOR == (LEVEL >= 1));
  static_assert(LWRCL_HAS_PARAMETER_YAML == (LEVEL >= 2));
  static_assert(LWRCL_HAS_CLOCK_OVERRIDE == (LEVEL >= 3));
  static_assert(LWRCL_HAS_SIM_TIME == (LEVEL >= 4));
  static_assert(LWRCL_HAS_PARAMETER_SERVICES == (LEVEL >= 4));
  rclcpp::init(0, nullptr);
  {
    auto node = rclcpp::Node::make_shared("profile_check");
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    node->declare_parameter<int>("fixed", 1, descriptor);
    assert(!node->set_parameter(rclcpp::Parameter("fixed", 2)).successful);
  }
  rclcpp::shutdown();
  rclcpp::executors::SingleThreadedExecutor single;
#if LWRCL_HAS_MULTI_EXECUTOR
  rclcpp::executors::MultiThreadedExecutor multi(2);
  assert(multi.get_number_of_threads() == 2);
#endif
  lwrcl::NodeParameters params;
  try {
    lwrcl::parse_parameter_arguments({"--ros-args", "-p", "value:=42"}, params);
    assert(LEVEL >= 2 && params.at("/**").at("value").as_int() == 42);
  } catch (const std::invalid_argument &) {
    assert(LEVEL < 2);
  }
  rclcpp::Clock clock(RCL_ROS_TIME);
  assert(!clock.ros_time_is_active());
#if LWRCL_HAS_CLOCK_OVERRIDE
  clock.enable_ros_time_override();
  clock.set_ros_time_override(rclcpp::Time(int64_t{42}));
  assert(clock.now().nanoseconds() == 42);
#endif
}
CPP

level=0
for profile in light basic standard extended all; do
    ./build_lwrcl.sh fastdds --profile "$profile" --src
    build=lwrcl/build-fastdds
    if [[ "$profile" != all ]]; then build+="-$profile"; fi
    prefix="$scratch/$profile"
    cmake --install "$build" --prefix "$prefix" > /dev/null
    cmp "$prefix/include/lwrcl_profile.hpp" "$build/src/common/include/lwrcl_profile.hpp"
    [[ -f "$build/src/fastdds/lwrcl/src/lwrcl.cpp" && ! -e "$build/src/tf2" ]]
    for api in rclcpp_action rclcpp_components rclcpp_lifecycle; do
        if ((level == 0)); then
            test ! -e "$prefix/include/$api"
        else
            test -d "$prefix/include/$api"
        fi
    done
    threshold=1
    for file in multi_executor.inc parameter_yaml.cpp clock_override.cpp node_sim_time.inc; do
        if ((level >= threshold)); then
            test -f "$build/src/common/src/$file"
        else
            test ! -e "$build/src/common/src/$file"
        fi
        ((++threshold))
    done
    "${CXX:-c++}" -std=c++17 -DLEVEL="$level" -I"$prefix/include" -I"$types/include" -I"$dds/include" \
        "$scratch/check.cpp" -L"$prefix/lib" -L"$types/lib" -L"$dds/lib" -llwrcl -lrcl_interfaces -lfastdds -lfastcdr -o "$scratch/check"
    LD_LIBRARY_PATH="$prefix/lib:$LD_LIBRARY_PATH" "$scratch/check"
    ((++level))
done
