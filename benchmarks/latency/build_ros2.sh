#!/bin/bash
# Build ROS 2 latency binary (works for both CycloneDDS and FastDDS rmw at runtime).
# Select ROS 2 Jazzy or Humble with ROS_ROOT.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="${SCRIPT_DIR}/src/ros2_latency.cpp"
OUT_DIR="${BIN_DIR:-${SCRIPT_DIR}/bin}"
BUILD_DIR="${SCRIPT_DIR}/build_ros2"
if [ -z "${ROS_ROOT:-}" ]; then
    if [ -f "/opt/ros/jazzy/setup.bash" ]; then
        ROS_ROOT="/opt/ros/jazzy"
    else
        ROS_ROOT="/opt/ros/humble"
    fi
fi

if [ ! -f "${ROS_ROOT}/setup.bash" ]; then
    echo "ERROR: ROS 2 not found at ${ROS_ROOT}"
    echo "  Set ROS_ROOT env var to your ROS 2 install prefix."
    exit 1
fi

mkdir -p "${OUT_DIR}" "${BUILD_DIR}"

# Generate a minimal CMakeLists.txt in the build dir
cat > "${BUILD_DIR}/CMakeLists.txt" << 'CMEOF'
cmake_minimum_required(VERSION 3.16)
project(ros2_latency)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Release)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
add_executable(delivery_ros2 DELIVERY_PLACEHOLDER)
target_compile_options(delivery_ros2 PRIVATE -O2)
ament_target_dependencies(delivery_ros2 rclcpp std_msgs sensor_msgs)
add_executable(lat_ros2 SRC_PLACEHOLDER)
ament_target_dependencies(lat_ros2 rclcpp std_msgs)
CMEOF

# Replace placeholder with actual source path
sed -i "s|SRC_PLACEHOLDER|${SRC}|g" "${BUILD_DIR}/CMakeLists.txt"
sed -i "s|DELIVERY_PLACEHOLDER|${SCRIPT_DIR}/src/delivery.cpp|g" "${BUILD_DIR}/CMakeLists.txt"

echo "=== Building ROS 2 latency binary ==="
# Temporarily disable nounset so ROS 2 setup.bash can use unset variables
set +u
source "${ROS_ROOT}/setup.bash"
set -u
cmake "${BUILD_DIR}" \
    -B "${BUILD_DIR}" \
    -DCMAKE_PREFIX_PATH="${ROS_ROOT}" \
    -DCMAKE_BUILD_TYPE=Release
cmake --build "${BUILD_DIR}" -j"$(nproc)"

cp "${BUILD_DIR}/lat_ros2" "${OUT_DIR}/lat_ros2"
cp "${BUILD_DIR}/delivery_ros2" "${OUT_DIR}/delivery_ros2"
echo "  -> ${OUT_DIR}/lat_ros2"
echo "  (use RMW_IMPLEMENTATION env var to select backend at runtime)"
echo ""
echo "Done."
