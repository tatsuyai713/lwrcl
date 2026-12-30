cmake_minimum_required(VERSION 3.16.3)
project(lwrcl_tests)

set(DDS_BACKEND "fastdds" CACHE STRING "DDS backend to use")
set_property(CACHE DDS_BACKEND PROPERTY STRINGS "fastdds" "cyclonedds" "rtidds" "vsomeip" "zenoh" "adaptive-autosar")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)
link_libraries(Threads::Threads)

if(APPLE)
    set(CMAKE_MACOSX_RPATH ON)
    set(CMAKE_BUILD_WITH_INSTALL_RPATH OFF)
    list(APPEND CMAKE_INSTALL_RPATH
        /opt/fast-dds/lib
        /opt/fast-dds-libs/lib
        /opt/cyclonedds/lib
        /opt/cyclonedds-libs/lib
        /opt/vsomeip/lib
        /opt/vsomeip-libs/lib)
endif()

include_directories(BEFORE ${CMAKE_CURRENT_SOURCE_DIR}/../lwrcl/common/include)

# --- Google Test ------------------------------------------------------------
# Prefer the repository-local copy used by yaml-cpp tests. CI runners can lose
# network/DNS after dependency installation, so tests must not require a late
# git clone during CMake configure.
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
set(LWRCL_LOCAL_GOOGLETEST_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}/../libraries/src/yaml-cpp/test/googletest-1.13.0")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  set(CMAKE_INCLUDE_SYSTEM_FLAG_CXX "-I")
endif()

if(EXISTS "${LWRCL_LOCAL_GOOGLETEST_DIR}/CMakeLists.txt")
  include_directories(BEFORE
    "${LWRCL_LOCAL_GOOGLETEST_DIR}/googletest/include"
    "${LWRCL_LOCAL_GOOGLETEST_DIR}/googlemock/include")
  add_subdirectory("${LWRCL_LOCAL_GOOGLETEST_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/googletest")
else()
  find_package(GTest QUIET)
  if(GTest_FOUND)
    if(NOT TARGET gtest)
      add_library(gtest ALIAS GTest::gtest)
    endif()
    if(NOT TARGET gtest_main)
      add_library(gtest_main ALIAS GTest::gtest_main)
    endif()
  else()
    include(FetchContent)
    FetchContent_Declare(
      googletest
      GIT_REPOSITORY https://github.com/google/googletest.git
      GIT_TAG        v1.18.0
    )
    FetchContent_MakeAvailable(googletest)
  endif()
endif()

enable_testing()

add_executable(test_serialized_buffer src/test_serialized_buffer.cpp)
target_link_libraries(test_serialized_buffer PRIVATE gtest_main gtest)
add_test(NAME test_serialized_buffer COMMAND test_serialized_buffer)

add_executable(test_inprocess src/test_inprocess.cpp)
target_link_libraries(test_inprocess PRIVATE gtest_main gtest)
add_test(NAME test_inprocess COMMAND test_inprocess)
set_tests_properties(test_inprocess PROPERTIES TIMEOUT 30)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(test_native_ipc src/test_native_ipc.cpp)
    target_link_libraries(test_native_ipc PRIVATE gtest_main gtest)
    add_test(NAME test_native_ipc COMMAND test_native_ipc)
    set_tests_properties(test_native_ipc PROPERTIES TIMEOUT 30)
endif()
option(LWRCL_CORE_ONLY "Run common core tests without middleware" OFF)
if(LWRCL_CORE_ONLY)
    if(UNIX)
        add_test(NAME check_idl_generators COMMAND bash "${CMAKE_CURRENT_SOURCE_DIR}/check_idl_generators.sh")
    endif()
    add_executable(test_middleware_executor_core src/test_middleware_executor_core.cpp)
    target_link_libraries(test_middleware_executor_core PRIVATE gtest_main gtest)
    add_test(NAME test_middleware_executor_core COMMAND test_middleware_executor_core)
    set_tests_properties(test_middleware_executor_core PROPERTIES TIMEOUT 30)
    add_executable(test_executor_core src/test_executor_core.cpp)
    target_link_libraries(test_executor_core PRIVATE gtest_main gtest)
    add_test(NAME test_executor_core COMMAND test_executor_core)
    set_tests_properties(test_executor_core PROPERTIES TIMEOUT 30)

    add_executable(test_common_runtime
        src/core_runtime_stub.cpp src/test_dds_rpc_core.cpp src/test_timer_limits.cpp src/test_wait_set_core.cpp src/test_qos.cpp src/test_qos_presets.cpp
        src/test_duration_limits.cpp src/test_clock_time_duration.cpp src/test_rate.cpp src/test_rate_compatibility.cpp
        ../lwrcl/common/src/common_runtime.cpp ../lwrcl/common/src/clock_override.cpp)
    target_compile_definitions(test_common_runtime PRIVATE LWRCL_TEST_CORE_ONLY=1)
    target_link_libraries(test_common_runtime PRIVATE gtest_main gtest)
    add_test(NAME test_common_runtime COMMAND test_common_runtime)
    set_tests_properties(test_common_runtime PROPERTIES TIMEOUT 30)
    return()
endif()

# --- DDS backend setup ------------------------------------------------------
if(DDS_BACKEND STREQUAL "fastdds")
    find_package(OpenSSL REQUIRED)
    find_package(fastcdr REQUIRED)
    find_package(foonathan_memory REQUIRED)
    find_package(fastdds REQUIRED)
    find_package(tinyxml2 REQUIRED)

    set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/fast-dds-libs)
    set(DDS_PREFIX_DEFAULT /opt/fast-dds)
    set(LWRCL_INSTALL_PREFIX "${LWRCL_INSTALL_PREFIX_DEFAULT}" CACHE PATH "LWRCL install prefix")
    set(DDS_PREFIX "${DDS_PREFIX_DEFAULT}" CACHE PATH "DDS install prefix")

    # Prefer source headers over stale installed copies so that fixes
    # take effect without requiring a reinstall of the library.
    include_directories(BEFORE ${CMAKE_CURRENT_SOURCE_DIR}/../lwrcl/fastdds/lwrcl/include)
    include_directories(${LWRCL_INSTALL_PREFIX}/include
                        ${LWRCL_INSTALL_PREFIX}/include/optionparser)
    link_directories(${LWRCL_INSTALL_PREFIX}/lib)

    if(APPLE)
        list(APPEND CMAKE_INSTALL_RPATH "${DDS_PREFIX}/lib" "${LWRCL_INSTALL_PREFIX}/lib")
    endif()

    set(DDS_LIBRARIES fastdds fastcdr OpenSSL::SSL OpenSSL::Crypto)

elseif(DDS_BACKEND STREQUAL "cyclonedds")
    set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/cyclonedds-libs)
    set(DDS_PREFIX_DEFAULT /opt/cyclonedds)
    set(LWRCL_INSTALL_PREFIX "${LWRCL_INSTALL_PREFIX_DEFAULT}" CACHE PATH "LWRCL install prefix")
    set(DDS_PREFIX "${DDS_PREFIX_DEFAULT}" CACHE PATH "DDS install prefix")

    # Prefer source headers over stale installed copies.
    include_directories(BEFORE ${CMAKE_CURRENT_SOURCE_DIR}/../lwrcl/cyclonedds/lwrcl/include)
    include_directories(${DDS_PREFIX}/include)
    include_directories(${DDS_PREFIX}/include/ddscxx)
    # iceoryx headers (required when CycloneDDS is built with ENABLE_SHM=ON)
    set(ICEORYX_PREFIX "${ICEORYX_PREFIX}" CACHE PATH "iceoryx install prefix")
    if(NOT ICEORYX_PREFIX)
      set(ICEORYX_PREFIX "/opt/iceoryx")
    endif()
    if(EXISTS "${ICEORYX_PREFIX}/lib/cmake")
      list(APPEND CMAKE_PREFIX_PATH "${ICEORYX_PREFIX}/lib/cmake")
      find_package(iceoryx_hoofs QUIET)
      find_package(iceoryx_posh QUIET)
      find_package(iceoryx_binding_c QUIET)
    endif()
    if(EXISTS "${ICEORYX_PREFIX}/include")
      include_directories(${ICEORYX_PREFIX}/include)
    endif()
    if(EXISTS "${ICEORYX_PREFIX}/lib")
      link_directories(${ICEORYX_PREFIX}/lib)
    endif()
    file(GLOB ICEORYX_INCLUDE_DIRS "${ICEORYX_PREFIX}/include/iceoryx/v*")
    foreach(dir ${ICEORYX_INCLUDE_DIRS})
      include_directories(${dir})
    endforeach()
    include_directories(${LWRCL_INSTALL_PREFIX}/include)
    link_directories(${LWRCL_INSTALL_PREFIX}/lib)
    link_directories(${DDS_PREFIX}/lib)

    if(APPLE)
        list(APPEND CMAKE_INSTALL_RPATH "${DDS_PREFIX}/lib" "${LWRCL_INSTALL_PREFIX}/lib")
    endif()

    # CycloneDDS built with SHM=ON may require explicit iceoryx linkage.
    set(CYCLONEDDS_SHM_LIBRARIES "")
    if(TARGET iceoryx_binding_c::iceoryx_binding_c)
      list(APPEND CYCLONEDDS_SHM_LIBRARIES iceoryx_binding_c::iceoryx_binding_c)
    elseif(EXISTS "${ICEORYX_PREFIX}/lib/libiceoryx_binding_c.so" OR EXISTS "${ICEORYX_PREFIX}/lib/libiceoryx_binding_c.dylib")
      list(APPEND CYCLONEDDS_SHM_LIBRARIES iceoryx_binding_c)
    endif()
    if(TARGET iceoryx_posh::iceoryx_posh)
      list(APPEND CYCLONEDDS_SHM_LIBRARIES iceoryx_posh::iceoryx_posh)
    elseif(EXISTS "${ICEORYX_PREFIX}/lib/libiceoryx_posh.so" OR EXISTS "${ICEORYX_PREFIX}/lib/libiceoryx_posh.dylib")
      list(APPEND CYCLONEDDS_SHM_LIBRARIES iceoryx_posh)
    endif()
    if(TARGET iceoryx_hoofs::iceoryx_hoofs)
      list(APPEND CYCLONEDDS_SHM_LIBRARIES iceoryx_hoofs::iceoryx_hoofs)
    elseif(EXISTS "${ICEORYX_PREFIX}/lib/libiceoryx_hoofs.so" OR EXISTS "${ICEORYX_PREFIX}/lib/libiceoryx_hoofs.dylib")
      list(APPEND CYCLONEDDS_SHM_LIBRARIES iceoryx_hoofs)
    endif()
    if(TARGET iceoryx_hoofs::iceoryx_platform)
      list(APPEND CYCLONEDDS_SHM_LIBRARIES iceoryx_hoofs::iceoryx_platform)
    elseif(EXISTS "${ICEORYX_PREFIX}/lib/libiceoryx_platform.so" OR EXISTS "${ICEORYX_PREFIX}/lib/libiceoryx_platform.dylib")
      list(APPEND CYCLONEDDS_SHM_LIBRARIES iceoryx_platform)
    endif()

    set(DDS_LIBRARIES ddsc ddscxx ${CYCLONEDDS_SHM_LIBRARIES})

elseif(DDS_BACKEND STREQUAL "rtidds")
    set(LWRCL_INSTALL_PREFIX /opt/rtidds-libs CACHE PATH "LWRCL install prefix")
    set(NDDSHOME "$ENV{NDDSHOME}" CACHE PATH "RTI Connext DDS installation")
    set(CONNEXTDDS_ARCH "$ENV{CONNEXTDDS_ARCH}" CACHE STRING "RTI Connext target architecture")
    if(NOT NDDSHOME OR NOT CONNEXTDDS_ARCH)
      message(FATAL_ERROR "Source an RTI rtisetenv script before building the rtidds backend")
    endif()
    include_directories(BEFORE ${CMAKE_CURRENT_SOURCE_DIR}/../lwrcl/rtidds/lwrcl/include)
    include_directories(${NDDSHOME}/include ${NDDSHOME}/include/ndds ${NDDSHOME}/include/ndds/hpp ${LWRCL_INSTALL_PREFIX}/include)
    add_compile_definitions(RTI_UNIX)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
      add_compile_definitions(RTI_LINUX)
    endif()
    link_directories(${NDDSHOME}/lib/${CONNEXTDDS_ARCH} ${LWRCL_INSTALL_PREFIX}/lib)
    set(DDS_LIBRARIES nddsmetp nddscpp2 nddsc nddscore dl m pthread rt)

elseif(DDS_BACKEND STREQUAL "vsomeip")
    set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/vsomeip-libs)
    set(VSOMEIP_PREFIX_DEFAULT /opt/vsomeip)
    set(LWRCL_INSTALL_PREFIX "${LWRCL_INSTALL_PREFIX_DEFAULT}" CACHE PATH "LWRCL install prefix")
    set(VSOMEIP_PREFIX "${VSOMEIP_PREFIX_DEFAULT}" CACHE PATH "vsomeip install prefix")

    # Prefer source headers over stale installed copies.
    # Standalone CDR headers and liblwrcl_cdr live under VSOMEIP_PREFIX (no CycloneDDS runtime).
    include_directories(BEFORE ${CMAKE_CURRENT_SOURCE_DIR}/../lwrcl/vsomeip/lwrcl/include)
    include_directories(${VSOMEIP_PREFIX}/include)
    include_directories(${LWRCL_INSTALL_PREFIX}/include)
    link_directories(${LWRCL_INSTALL_PREFIX}/lib)
    link_directories(${VSOMEIP_PREFIX}/lib)

    if(APPLE)
        list(APPEND CMAKE_INSTALL_RPATH "${VSOMEIP_PREFIX}/lib" "${LWRCL_INSTALL_PREFIX}/lib")
    endif()

    set(DDS_LIBRARIES vsomeip3 lwrcl_cdr)
elseif(DDS_BACKEND STREQUAL "zenoh")
    set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/zenoh-libs)
    set(ZENOH_PREFIX_DEFAULT /opt/zenoh)
    set(LWRCL_INSTALL_PREFIX "${LWRCL_INSTALL_PREFIX_DEFAULT}" CACHE PATH "LWRCL install prefix")
    set(ZENOH_PREFIX "${ZENOH_PREFIX_DEFAULT}" CACHE PATH "zenoh install prefix")

    list(APPEND CMAKE_PREFIX_PATH "${ZENOH_PREFIX}/lib/cmake")
    find_package(zenohc REQUIRED)
    find_package(zenohcxx REQUIRED)

    include_directories(BEFORE ${CMAKE_CURRENT_SOURCE_DIR}/../lwrcl/zenoh/lwrcl/include)
    include_directories(${ZENOH_PREFIX}/include)
    include_directories(${LWRCL_INSTALL_PREFIX}/include)
    link_directories(${LWRCL_INSTALL_PREFIX}/lib)
    link_directories(${ZENOH_PREFIX}/lib)

    if(APPLE)
        list(APPEND CMAKE_INSTALL_RPATH "${ZENOH_PREFIX}/lib" "${LWRCL_INSTALL_PREFIX}/lib")
    endif()

    set(DDS_LIBRARIES zenohcxx::zenohc lwrcl_cdr)
elseif(DDS_BACKEND STREQUAL "adaptive-autosar")
    set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/autosar-ap-libs)
    set(AUTOSAR_AP_PREFIX_DEFAULT /opt/autosar-ap)
    set(DDS_PREFIX_DEFAULT /opt/cyclonedds)
    set(ICEORYX_PREFIX_DEFAULT /opt/iceoryx)
    set(VSOMEIP_PREFIX_DEFAULT /opt/vsomeip)
    set(LWRCL_INSTALL_PREFIX "${LWRCL_INSTALL_PREFIX_DEFAULT}" CACHE PATH "LWRCL install prefix")
    set(AUTOSAR_AP_PREFIX "${AUTOSAR_AP_PREFIX_DEFAULT}" CACHE PATH "Adaptive AUTOSAR install prefix")
    set(AUTOSAR_GENERATED_PROXY_SKELETON_DIR
        "${LWRCL_INSTALL_PREFIX}/share/lwrcl/autosar/generated"
        CACHE PATH "Adaptive AUTOSAR generated proxy/skeleton include directory")
    set(DDS_PREFIX "${DDS_PREFIX_DEFAULT}" CACHE PATH "CycloneDDS install prefix")
    set(ICEORYX_PREFIX "${ICEORYX_PREFIX_DEFAULT}" CACHE PATH "iceoryx install prefix")
    set(VSOMEIP_PREFIX "${VSOMEIP_PREFIX_DEFAULT}" CACHE PATH "vsomeip install prefix")

    list(APPEND CMAKE_PREFIX_PATH
      "${AUTOSAR_AP_PREFIX}/lib/cmake/AdaptiveAutosarAP"
      "${DDS_PREFIX}/lib/cmake"
      "${ICEORYX_PREFIX}/lib/cmake"
      "${VSOMEIP_PREFIX}/lib/cmake")
    find_package(AdaptiveAutosarAP REQUIRED)

    include_directories(BEFORE ${CMAKE_CURRENT_SOURCE_DIR}/../lwrcl/adaptive-autosar/lwrcl/include)
    include_directories(BEFORE ${AUTOSAR_GENERATED_PROXY_SKELETON_DIR})
    include_directories(${LWRCL_INSTALL_PREFIX}/include)
    include_directories(${AUTOSAR_AP_PREFIX}/include)
    include_directories(${DDS_PREFIX}/include)
    include_directories(${DDS_PREFIX}/include/ddscxx)
    include_directories(${VSOMEIP_PREFIX}/include)
    include_directories(${ICEORYX_PREFIX}/include)
    file(GLOB ICEORYX_INCLUDE_DIRS "${ICEORYX_PREFIX}/include/iceoryx/v*")
    foreach(dir ${ICEORYX_INCLUDE_DIRS})
      include_directories(${dir})
    endforeach()

    link_directories(${LWRCL_INSTALL_PREFIX}/lib)
    link_directories(${AUTOSAR_AP_PREFIX}/lib)
    link_directories(${DDS_PREFIX}/lib)
    link_directories(${VSOMEIP_PREFIX}/lib)
    link_directories(${ICEORYX_PREFIX}/lib)

    if(APPLE)
        list(APPEND CMAKE_INSTALL_RPATH
          "${LWRCL_INSTALL_PREFIX}/lib"
          "${AUTOSAR_AP_PREFIX}/lib"
          "${DDS_PREFIX}/lib"
          "${VSOMEIP_PREFIX}/lib"
          "${ICEORYX_PREFIX}/lib")
    endif()

    add_compile_definitions(
      ARA_COM_USE_CYCLONEDDS=1
      ARA_COM_USE_VSOMEIP=1
      ARA_COM_USE_ICEORYX=1)

    set(DDS_LIBRARIES
      AdaptiveAutosarAP::ara_core
      AdaptiveAutosarAP::ara_com)
else()
    message(FATAL_ERROR "Unknown DDS_BACKEND: ${DDS_BACKEND}. Use 'fastdds', 'cyclonedds', 'rtidds', 'vsomeip', or 'adaptive-autosar'.")
endif()

# --- Common link libraries ---------------------------------------------------
set(COMMON_MESSAGE_LIBS std_msgs sensor_msgs geometry_msgs builtin_interfaces rosgraph_msgs)
if(DDS_BACKEND STREQUAL "fastdds" OR DDS_BACKEND STREQUAL "cyclonedds" OR DDS_BACKEND STREQUAL "rtidds" OR DDS_BACKEND STREQUAL "zenoh")
    list(APPEND COMMON_MESSAGE_LIBS fixedsized_msgs)
endif()
list(APPEND COMMON_MESSAGE_LIBS rcl_interfaces)

set(COMMON_LIBS ${DDS_LIBRARIES} ${COMMON_MESSAGE_LIBS} lwrcl yaml-cpp gtest gtest_main)

# --- Helper macro to add a test executable -----------------------------------
macro(add_lwrcl_test TEST_NAME TEST_SOURCE)
    add_executable(${TEST_NAME} ${TEST_SOURCE})
    target_link_libraries(${TEST_NAME} PRIVATE ${COMMON_LIBS})
    target_compile_definitions(${TEST_NAME} PRIVATE
      LWRCL_TEST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
    if(DDS_BACKEND STREQUAL "fastdds")
      target_compile_definitions(${TEST_NAME} PRIVATE LWRCL_BACKEND_FASTDDS=1)
    elseif(DDS_BACKEND STREQUAL "cyclonedds")
      target_compile_definitions(${TEST_NAME} PRIVATE LWRCL_BACKEND_CYCLONEDDS=1)
    elseif(DDS_BACKEND STREQUAL "rtidds")
      target_compile_definitions(${TEST_NAME} PRIVATE LWRCL_BACKEND_RTIDDS=1)
    elseif(DDS_BACKEND STREQUAL "vsomeip")
      target_compile_definitions(${TEST_NAME} PRIVATE LWRCL_BACKEND_VSOMEIP=1)
    elseif(DDS_BACKEND STREQUAL "zenoh")
      target_compile_definitions(${TEST_NAME} PRIVATE LWRCL_BACKEND_ZENOH=1)
    elseif(DDS_BACKEND STREQUAL "adaptive-autosar")
      target_compile_definitions(${TEST_NAME} PRIVATE LWRCL_BACKEND_ADAPTIVE_AUTOSAR=1)
      target_include_directories(${TEST_NAME} BEFORE PRIVATE ${AUTOSAR_GENERATED_PROXY_SKELETON_DIR})
      target_compile_options(${TEST_NAME} PRIVATE
        "$<$<COMPILE_LANGUAGE:CXX>:-include>"
        "$<$<COMPILE_LANGUAGE:CXX>:${AUTOSAR_GENERATED_PROXY_SKELETON_DIR}/lwrcl_autosar_proxy_skeleton.hpp>")
    endif()
    add_test(NAME ${TEST_NAME} COMMAND ${TEST_NAME})
    set_tests_properties(${TEST_NAME} PROPERTIES TIMEOUT 120)
endmacro()

# ============================================================================
# Common tests (both backends)
# ============================================================================

# 1. Publisher-Subscriber Pub/Sub with std_msgs::String
add_lwrcl_test(test_pubsub_string         src/test_pubsub_string.cpp)

if(DDS_BACKEND STREQUAL "vsomeip")
    add_lwrcl_test(test_vsomeip_queue src/test_vsomeip_queue.cpp)
endif()

# 2. Executor-based Pub+Sub
add_lwrcl_test(test_pubsub_executor       src/test_pubsub_executor.cpp)

# 3. Timer callback
add_lwrcl_test(test_timer                 src/test_timer.cpp)

# 4. WaitSet
add_lwrcl_test(test_waitset               src/test_waitset.cpp)

# 5. Service Server / Client
add_lwrcl_test(test_service               src/test_service.cpp)

# 6. Node creation and properties
add_lwrcl_test(test_node                  src/test_node.cpp)

# 7. Parameter declare/get
add_lwrcl_test(test_parameter             src/test_parameter.cpp)

# 8. QoS configuration
add_lwrcl_test(test_qos                   src/test_qos.cpp)

# 9. Clock / Time / Duration
add_lwrcl_test(test_clock_time_duration   src/test_clock_time_duration.cpp)
add_lwrcl_test(test_duration_limits       src/test_duration_limits.cpp)

# 10. Rate / WallRate
add_lwrcl_test(test_rate                  src/test_rate.cpp)
add_lwrcl_test(test_rate_compatibility    src/test_rate_compatibility.cpp)

# 11. Logger
add_lwrcl_test(test_logger                src/test_logger.cpp)

# 12. Serialization
add_lwrcl_test(test_serialization         src/test_serialization.cpp)

# 13. MultiThreadedExecutor
add_lwrcl_test(test_multi_executor        src/test_multi_executor.cpp)

# 14. Pub/Sub with sensor_msgs::Image
add_lwrcl_test(test_pubsub_image          src/test_pubsub_image.cpp)

# 15. spin_some
add_lwrcl_test(test_spin_some             src/test_spin_some.cpp)

# 16. Namespace support
add_lwrcl_test(test_namespace             src/test_namespace.cpp)

# 17. Timer control (cancel/reset)
add_lwrcl_test(test_timer_control         src/test_timer_control.cpp)

# 18. QoS presets
add_lwrcl_test(test_qos_presets           src/test_qos_presets.cpp)

# Simulation time: use_sim_time + /clock
add_lwrcl_test(test_sim_time              src/test_sim_time.cpp)

set(profile_header "${LWRCL_INSTALL_PREFIX}/include/lwrcl_profile.hpp")
if(EXISTS "${profile_header}")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${profile_header}")
    file(STRINGS "${profile_header}" discovery_enabled REGEX "^#define LWRCL_HAS_GRAPH_DISCOVERY 1$")
endif()
if(discovery_enabled AND UNIX AND DDS_BACKEND MATCHES "^(fastdds|cyclonedds|rtidds|vsomeip)$")
    add_lwrcl_test(test_graph_discovery src/test_graph_discovery.cpp)
endif()

# These integration tests create dynamic topic names. Adaptive AUTOSAR
# requires each service and topic to be in its deployment manifest.
if(DDS_BACKEND MATCHES "^(fastdds|cyclonedds|rtidds|vsomeip|zenoh)$")
    add_lwrcl_test(test_parameter_services src/test_parameter_services.cpp)
    add_lwrcl_test(test_lifecycle src/test_lifecycle.cpp)
    target_link_libraries(test_lifecycle PRIVATE lifecycle_msgs)
    add_lwrcl_test(test_action src/test_action.cpp)
    target_link_libraries(test_action PRIVATE std_srvs action_msgs example_interfaces unique_identifier_msgs)

    add_library(test_component_lib MODULE src/test_component_lib.cpp)
    target_link_libraries(test_component_lib PRIVATE ${DDS_LIBRARIES} ${COMMON_MESSAGE_LIBS} lwrcl)
    add_lwrcl_test(test_component_loading src/test_component_loading.cpp)
    target_link_libraries(test_component_loading PRIVATE ${CMAKE_DL_LIBS})
    target_compile_definitions(test_component_loading PRIVATE LWRCL_TEST_COMPONENT_LIB="$<TARGET_FILE:test_component_lib>")
    add_dependencies(test_component_loading test_component_lib)
endif()

# rclcpp API conformance (the same source also builds against real rclcpp)
if(DDS_BACKEND STREQUAL "zenoh")
    add_lwrcl_test(test_rclcpp_conformance src/test_rclcpp_conformance.cpp)
    target_link_libraries(test_rclcpp_conformance PRIVATE std_srvs rcl_interfaces)
    add_lwrcl_test(test_node_interfaces src/test_node_interfaces.cpp)
    target_link_libraries(test_node_interfaces PRIVATE lifecycle_msgs ${CMAKE_DL_LIBS})
    target_compile_definitions(test_node_interfaces PRIVATE LWRCL_TEST_COMPONENT_LIB="$<TARGET_FILE:test_component_lib>")
    add_dependencies(test_node_interfaces test_component_lib)
    # Executors, callback groups, WaitSet, client futures and generic topics
    add_lwrcl_test(test_rclcpp_executor_features src/test_rclcpp_executor_features.cpp)
    target_link_libraries(test_rclcpp_executor_features PRIVATE std_srvs)
endif()

# ============================================================================
# Backend transport fast-path tests
# ============================================================================
# 19. Normal ROS-compatible publish/subscribe API
add_lwrcl_test(test_zero_copy             src/test_zero_copy.cpp)
target_link_libraries(test_zero_copy PRIVATE fixedsized_msgs)

if(DDS_BACKEND STREQUAL "cyclonedds")
    # 20. iceoryx SHM path with fixed-size messages and normal API
    add_lwrcl_test(test_shm_zero_copy     src/test_shm_zero_copy.cpp)
elseif(DDS_BACKEND STREQUAL "fastdds")
    # 20. FastDDS SHM/DataSharing path with fixed-size messages and normal API
    add_lwrcl_test(test_shm_zero_copy     src/test_shm_zero_copy.cpp)
elseif(DDS_BACKEND STREQUAL "zenoh")
    # 20. rmw_zenoh_cpp wire-protocol compatibility test
    add_lwrcl_test(test_zenoh_compat      src/test_zenoh_compat.cpp)
    # 21. SubscriberWaitSet start/stop lost-wakeup regression (stress test)
    add_lwrcl_test(test_zenoh_waitset_stop src/test_zenoh_waitset_stop.cpp)
endif()

if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND (DDS_BACKEND STREQUAL "cyclonedds" OR DDS_BACKEND STREQUAL "fastdds"))
  add_lwrcl_test(test_native_idl src/test_native_idl.cpp)
endif()
