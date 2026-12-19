#!/usr/bin/env bash
# Exercise the installed API and the source selection with Fast DDS or RTI Connext DDS.
set -euo pipefail
cd "$(dirname "$0")/.."
scratch=$(mktemp -d)
trap 'rm -rf "$scratch"' EXIT
backend=${1:-fastdds}
case "$backend" in
    fastdds)
        dds=${DDS_PREFIX:-/opt/fast-dds}
        types=${LWRCL_PREFIX:-/opt/fast-dds-libs}
        flags=(-I"$dds/include")
        libdir="$dds/lib"
        libs=(-lfastdds -lfastcdr)
        ;;
    rtidds)
        dds=${NDDSHOME:?Source the RTI rtisetenv script first}
        types=${LWRCL_PREFIX:-/opt/rtidds-libs}
        flags=(-DRTI_UNIX -DRTI_LINUX -I"$dds/include" -I"$dds/include/ndds" -I"$dds/include/ndds/hpp")
        libdir="$dds/lib/${CONNEXTDDS_ARCH:?Missing RTI target architecture}"
        libs=(-lnddsmetp -lnddscpp2 -lnddsc -lnddscore -pthread -ldl -lrt)
        ;;
    *) echo "Usage: $0 [fastdds|rtidds]" >&2; exit 2 ;;
esac
export LD_LIBRARY_PATH="$libdir:$types/lib:${LD_LIBRARY_PATH:-}"
if ./build_lwrcl.sh "$backend" --profile unknown; then exit 1; fi

cat >"$scratch/check.cpp" <<'CPP'
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <cassert>
#include <stdexcept>

int main(int argc, char **argv) {
  static_assert(LWRCL_HAS_GRAPH_DISCOVERY == (LEVEL == 4));
  static_assert(LWRCL_HAS_MULTI_EXECUTOR == 1);
  static_assert(LWRCL_HAS_PARAMETER_YAML == (LEVEL >= 1));
  static_assert(LWRCL_HAS_CLOCK_OVERRIDE == (LEVEL >= 2));
  static_assert(LWRCL_HAS_SIM_TIME == (LEVEL >= 3));
  static_assert(LWRCL_HAS_PARAMETER_SERVICES == (LEVEL >= 4));
  rclcpp::init(0, nullptr);
  {
    auto node = rclcpp::Node::make_shared("profile_check");
    assert(node->get_node_names().empty() == (LEVEL < 4));
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    node->declare_parameter<int>("fixed", 1, descriptor);
    assert(!node->set_parameter(rclcpp::Parameter("fixed", 2)).successful);
  }
  rclcpp::executors::SingleThreadedExecutor single;
  rclcpp::executors::MultiThreadedExecutor multi(2);
  assert(multi.get_number_of_threads() == 2);
  rclcpp::shutdown();
  lwrcl::NodeParameters params;
  try {
    lwrcl::parse_parameter_arguments({"--ros-args", "-p", "value:=42"}, params);
    assert(LEVEL >= 1 && params.at("/**").at("value").as_int() == 42);
  } catch (const std::invalid_argument &) {
    assert(LEVEL < 1);
  }
  assert(argc == 2);
  try {
    lwrcl::parse_parameter_arguments({"--ros-args", "--params-file", argv[1]}, params);
    assert(LEVEL >= 1 && params.at("profile_check").at("from_file").as_int() == 37);
  } catch (const std::invalid_argument &) {
    assert(LEVEL == 0);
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

printf 'profile_check:\n  ros__parameters:\n    from_file: 37\n' >"$scratch/params.yaml"
level=0
for profile in light basic standard extended all; do
    ./build_lwrcl.sh "$backend" --profile "$profile" --src
    build="lwrcl/build-${backend}"
    if [[ "$profile" != all ]]; then build+="-$profile"; fi
    prefix="$scratch/$profile"
    cmake --install "$build" --prefix "$prefix" > /dev/null
    if ((level == 0)); then
        # Standalone value types must compile without the transport or generated IDL.
        sources=()
        for api in rate clock time duration qos timer parameter parameter_value logging init_options serialized_message future_return_code; do
            sources+=("$scratch/$api.cpp")
            printf '#include <rclcpp/%s.hpp>\n' "$api" >"$scratch/$api.cpp"
        done
        mkdir -p "$scratch/standalone/rclcpp"
        printf '#error Unexpected transport dependency\n' >"$scratch/standalone/lwrcl.hpp"
        printf '#error Unexpected umbrella dependency\n' >"$scratch/standalone/rclcpp/rclcpp.hpp"
        "${CXX:-c++}" -std=c++17 -I"$scratch/standalone" -I"$prefix/include" -fsyntax-only "${sources[@]}"
    fi
    cmp "$prefix/include/lwrcl_profile.hpp" "$build/src/common/include/lwrcl_profile.hpp"
    [[ -f "$build/src/$backend/lwrcl/src/lwrcl.cpp" && ! -e "$build/src/tf2" ]]
    for api in rclcpp_action rclcpp_components rclcpp_lifecycle; do
        if ((level < 4)); then
            test ! -e "$prefix/include/$api"
        else
            test -d "$prefix/include/$api"
        fi
    done
    test -f "$build/src/common/src/multi_executor.inc"
    if ((level == 4)); then
        test ! -e "$build/src/common/src/parameter_services_disabled.inc"
        test -f "$prefix/include/core/graph.hpp"
    else
        test -f "$build/src/common/src/parameter_services_disabled.inc"
        test ! -e "$prefix/include/core/graph.hpp"
    fi
    for file in src/graph_discovery.cpp include/core/graph.hpp; do
        if ((level == 4)); then
            test -f "$build/src/common/$file"
        else
            test ! -e "$build/src/common/$file"
        fi
    done
    threshold=1
    for file in parameter_yaml.cpp clock_override.cpp node_sim_time.inc parameter_services.inc; do
        if ((level >= threshold)); then
            test -f "$build/src/common/src/$file"
        else
            test ! -e "$build/src/common/src/$file"
        fi
        ((++threshold))
    done
    "${CXX:-c++}" -std=c++17 -DLEVEL="$level" -I"$prefix/include" -I"$types/include" "${flags[@]}" \
        "$scratch/check.cpp" -L"$prefix/lib" -L"$types/lib" -L"$libdir" -llwrcl -lrcl_interfaces "${libs[@]}" -o "$scratch/check"
    LWRCL_GRAPH_DIR="$prefix/graph" LD_LIBRARY_PATH="$prefix/lib:$LD_LIBRARY_PATH" "$scratch/check" "$scratch/params.yaml"
    if ((level < 4)); then test ! -e "$prefix/graph"; fi
    ((++level))
done

# Reusing an installation prefix should also remove the optional APIs.
cmake --install "lwrcl/build-${backend}-basic" --prefix "$scratch/all" > /dev/null
for header in core/graph.hpp rclcpp_action/rclcpp_action.hpp rclcpp_components/component_manager.hpp \
              rclcpp_lifecycle/lifecycle_node.hpp rclcpp/parameter_client.hpp; do
    test ! -e "$scratch/all/include/$header"
done
