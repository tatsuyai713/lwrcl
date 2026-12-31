cmake_minimum_required(VERSION 3.20)
option(HOST_ONCE "Run one echo with Linux zenoh-pico" OFF)
if(NOT HOST_ONCE)
  find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
endif()
project(lwrcl_pico LANGUAGES C CXX)
if(HOST_ONCE)
  add_executable(app)
  add_library(lwrcl STATIC)
  target_compile_features(lwrcl PUBLIC cxx_std_17)
  target_include_directories(lwrcl PRIVATE ${PICO}/include)
  target_compile_definitions(lwrcl PRIVATE ZENOH_LINUX)
  target_compile_definitions(app PRIVATE HOST_ONCE)
  target_link_libraries(lwrcl PRIVATE ${PICO_LIB})
else()
  zephyr_library_named(lwrcl)
  if(CONFIG_BOARD_STM32N6570_DK)
    # Pico 1.9.0's bundled config.h overrides the Zephyr feature flags.
    # Keep the source checkout shared with the other boards unchanged.
    set(config_header "${ZEPHYR_ZENOH_PICO_MODULE_DIR}/include/zenoh-pico/config.h")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${config_header}")
    file(READ "${config_header}" pico_config)
    string(REGEX REPLACE "#define Z_FEATURE_(SCOUTING|LINK_UDP_UNICAST|LINK_UDP_MULTICAST|QUERY|QUERYABLE) [01]" ""
      pico_config "${pico_config}")
    # The static TCP client needs no peer-mode transport.
    string(REPLACE "#define Z_FEATURE_UNICAST_PEER 1"
      "#define Z_FEATURE_UNICAST_PEER 0" pico_config "${pico_config}")
    set(config_dir "${CMAKE_CURRENT_BINARY_DIR}/pico-config")
    file(WRITE "${config_dir}/zenoh-pico/config.h" "${pico_config}")
    target_include_directories(zephyr_interface BEFORE INTERFACE "${config_dir}")
  endif()
  # The 1.9.0 Zephyr module omits the runtime sources and expects <version.h>.
  zephyr_include_directories(${ZEPHYR_BINARY_DIR}/include/generated/zephyr)
  target_sources(lwrcl PRIVATE ${ZEPHYR_ZENOH_PICO_MODULE_DIR}/src/runtime/executor.c
    ${ZEPHYR_ZENOH_PICO_MODULE_DIR}/src/runtime/background_executor.c)
endif()

set(TYPE std_msgs/msg/String CACHE STRING "ROS message")
set(IDL_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../data_types/src/ros-data-types-cyclonedds/src" CACHE PATH "IDL tree")
set(ROS_SHARE "" CACHE PATH "ROS interface JSON tree")
set(ROUTER "tcp/192.168.1.10:7447" CACHE STRING "Zenoh locator")
set(DOMAIN 0 CACHE STRING "ROS_DOMAIN_ID")
set(APP_SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/main.cpp" CACHE FILEPATH "rclcpp application")
if(NOT DOMAIN MATCHES "^[0-9]+$")
  message(FATAL_ERROR "Use a numeric ROS domain")
endif()
if(NOT EXISTS "${CYCLONE_CXX}/src/ddscxx")
  message(FATAL_ERROR "Set CYCLONE_CXX to the cyclonedds-cxx 11.1.0 source directory")
endif()
find_program(IDLC idlc REQUIRED NO_CMAKE_FIND_ROOT_PATH)
find_program(HOST_PYTHON python3 REQUIRED NO_CMAKE_FIND_ROOT_PATH)
set(gen "${CMAKE_CURRENT_BINARY_DIR}/bindings")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS generate.py ../../scripts/expose_idl_members.py ../../scripts/install_lwrcl_cdr.sh)
execute_process(COMMAND ${HOST_PYTHON} -B ${CMAKE_CURRENT_SOURCE_DIR}/generate.py
  ${TYPE} ${gen} --idlc ${IDLC} --root ${IDL_ROOT} --share "${ROS_SHARE}"
  COMMAND_ERROR_IS_FATAL ANY)
include(${gen}/sources.cmake)
execute_process(COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/install_lwrcl_cdr.sh
  --src ${CYCLONE_CXX} --prefix ${gen} --build-dir ${gen}/stage --headers-only
  COMMAND_ERROR_IS_FATAL ANY)
set(cdr ${CYCLONE_CXX}/src/ddscxx/src/org/eclipse/cyclonedds/core/cdr)
target_sources(app PRIVATE ${APP_SOURCE})
target_link_libraries(app PRIVATE lwrcl)
target_sources(lwrcl PRIVATE pico.cpp transport.c ${messages}
  ${cdr}/basic_cdr_ser.cpp ${cdr}/cdr_stream.cpp ${cdr}/entity_properties.cpp)
target_include_directories(lwrcl PUBLIC . ../common/include ../common/src ${gen} ${gen}/include)
target_compile_definitions(lwrcl PRIVATE ROUTER="${ROUTER}" DOMAIN="${DOMAIN}"
  PUBLIC LWRCL_ZENOH_PICO)
