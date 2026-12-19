cmake_minimum_required(VERSION 3.16.3)
project("apps")

set(DDS_BACKEND "fastdds" CACHE STRING "DDS backend to use")
set_property(CACHE DDS_BACKEND PROPERTY STRINGS "native" "fastdds" "cyclonedds" "rtidds" "vsomeip" "zenoh" "adaptive-autosar")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(LWRCL_NATIVE_IPC AND NOT DDS_BACKEND STREQUAL "native")
    message(FATAL_ERROR "Native IPC requires -DDDS_BACKEND=native. Mixing Native and middleware is unsupported.")
endif()
if(DDS_BACKEND STREQUAL "native")
    if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
        message(FATAL_ERROR "Native IPC requires Linux")
    endif()
    set(LWRCL_INSTALL_PREFIX "/opt/native-libs" CACHE PATH "Standalone Native installation")
    if(NOT EXISTS "${LWRCL_INSTALL_PREFIX}/lib/liblwrcl_native.so")
        message(FATAL_ERROR "Install the standalone Native runtime first")
    endif()
    find_package(Threads REQUIRED)
    add_compile_definitions(LWRCL_NATIVE_IPC=1)
    include_directories(BEFORE "${LWRCL_INSTALL_PREFIX}/include")
    link_directories("${LWRCL_INSTALL_PREFIX}/lib")
    add_library(lwrcl INTERFACE)
    target_link_libraries(lwrcl INTERFACE "${LWRCL_INSTALL_PREFIX}/lib/liblwrcl_native.so"
        rcl_interfaces "${LWRCL_INSTALL_PREFIX}/lib/liblwrcl_cdr.a" Threads::Threads)
    set(DDS_LIBRARIES "")
    add_subdirectory(lwrcl_example)
    return()
endif()

link_libraries(rcl_interfaces)

if(APPLE)
    set(CMAKE_MACOSX_RPATH ON)
    set(CMAKE_BUILD_WITH_INSTALL_RPATH OFF)
endif()

find_package(Threads REQUIRED)
link_libraries(Threads::Threads)

# Android builds only lwrcl_example by default; the advanced examples are
# added with -DLWRCL_BUILD_ADVANCED=ON (apps/advanced/build_and_run_advanced_android.sh).
option(LWRCL_BUILD_ADVANCED "Build apps/advanced on Android and for the zenoh backend" OFF)

if(ANDROID)
    # Find the lwrcl libraries next to the executable without LD_LIBRARY_PATH:
    #   deploy_android.sh layout  <dir>/<exe> + <dir>/lib/
    #   install prefix layout     bin/<exe>, bin/advanced/<exe> + lib/
    # (CMake ignores CMAKE_*_RPATH on Android, so pass it to the linker.)
    add_link_options("LINKER:--enable-new-dtags,-rpath,\$ORIGIN/lib:\$ORIGIN/../lib:\$ORIGIN/../../lib")
endif()

if(DDS_BACKEND STREQUAL "fastdds")
    if(NOT fastcdr_FOUND)
        find_package(fastcdr REQUIRED)
    endif()
    if(NOT foonathan_memory_FOUND)
        find_package(foonathan_memory REQUIRED)
    endif()
    if(NOT fastdds_FOUND)
        find_package(fastdds REQUIRED)
    endif()
    if(NOT tinyxml2_FOUND)
        find_package(tinyxml2 REQUIRED)
    endif()

    if(${CMAKE_SYSTEM_NAME} STREQUAL "QNX")
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/qnx/fast-dds-libs)
    else()
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/fast-dds-libs)
    endif()

    set(LWRCL_INSTALL_PREFIX "$ENV{LWRCL_PREFIX}" CACHE PATH "LWRCL install prefix")
    if(NOT LWRCL_INSTALL_PREFIX)
        set(LWRCL_INSTALL_PREFIX "${LWRCL_INSTALL_PREFIX_DEFAULT}" CACHE PATH "LWRCL install prefix" FORCE)
    endif()

    set(ROS_DATA_TYPES_INCLUDE_PATH ${LWRCL_INSTALL_PREFIX}/include)
    set(FASTDDS_UPDATE_HEADERS_SCRIPT
        "${CMAKE_SOURCE_DIR}/../data_types/src/ros-data-types-for-fastdds/scripts/update_headers.sh")
    if(NOT EXISTS "${FASTDDS_UPDATE_HEADERS_SCRIPT}")
        set(FASTDDS_UPDATE_HEADERS_SCRIPT "${ROS_DATA_TYPES_INCLUDE_PATH}/../bin/update_headers.sh")
    endif()
    include_directories(${LWRCL_INSTALL_PREFIX}/include
                        ${LWRCL_INSTALL_PREFIX}/include/optionparser)
    link_directories(${LWRCL_INSTALL_PREFIX}/lib)

    if(APPLE)
        list(APPEND CMAKE_INSTALL_RPATH "${LWRCL_INSTALL_PREFIX}/lib")
    endif()

    set(DDS_LIBRARIES fastdds fastcdr CACHE INTERNAL "DDS link libraries")

    # Common apps
    add_subdirectory(lwrcl_example)

    # Android builds only the core examples (no OpenCV / host tool deps).
    if(NOT ANDROID)
    if(NOT ${CMAKE_SYSTEM_NAME} STREQUAL "QNX")
        add_subdirectory(ROSTypeImagePubSubEdge)
        add_subdirectory(ROSTypeImagePubSubMono)
        add_subdirectory(ROSTypeImagePubSubExecutor)
    endif()

    # Fast DDS only apps
    add_subdirectory(ROSTypeImagePubSub)
    add_subdirectory(CustomROSTypeDataPublisher)
    if(TARGET fastrtps)
        # Legacy Fast-RTPS v2 raw DDS sample
        add_subdirectory(HelloWorldExample)
    endif()

    # ROS 2 .msg auto-conversion demo
    add_subdirectory(ros_msg_example)
    add_subdirectory(ros_msg_mixed_example)

    # Advanced examples
    add_subdirectory(advanced)
    endif()
    if(ANDROID AND LWRCL_BUILD_ADVANCED)
        add_subdirectory(advanced)
    endif()

elseif(DDS_BACKEND STREQUAL "cyclonedds")
    if(${CMAKE_SYSTEM_NAME} STREQUAL "QNX")
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/qnx/cyclonedds-libs)
        set(DDS_PREFIX_DEFAULT /opt/qnx/cyclonedds)
        set(ICEORYX_PREFIX_DEFAULT /opt/qnx/iceoryx)
    else()
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/cyclonedds-libs)
        set(DDS_PREFIX_DEFAULT /opt/cyclonedds)
        set(ICEORYX_PREFIX_DEFAULT /opt/iceoryx)
    endif()

    set(LWRCL_INSTALL_PREFIX "$ENV{LWRCL_PREFIX}" CACHE PATH "LWRCL install prefix")
    if(NOT LWRCL_INSTALL_PREFIX)
        set(LWRCL_INSTALL_PREFIX "${LWRCL_INSTALL_PREFIX_DEFAULT}" CACHE PATH "LWRCL install prefix" FORCE)
    endif()
    set(DDS_PREFIX "$ENV{DDS_PREFIX}" CACHE PATH "DDS install prefix")
    if(NOT DDS_PREFIX)
        set(DDS_PREFIX "${DDS_PREFIX_DEFAULT}" CACHE PATH "DDS install prefix" FORCE)
    endif()

    include_directories(SYSTEM ${DDS_PREFIX}/include)
    include_directories(SYSTEM ${DDS_PREFIX}/include/ddscxx)

    set(ICEORYX_PREFIX "$ENV{ICEORYX_PREFIX}" CACHE PATH "iceoryx install prefix")
    if(NOT ICEORYX_PREFIX)
        set(ICEORYX_PREFIX "${ICEORYX_PREFIX_DEFAULT}")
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

    set(CYCLONEDDS_SHM_LIBRARIES "")
    foreach(_iox_pair "iceoryx_binding_c::iceoryx_binding_c:iceoryx_binding_c"
                      "iceoryx_posh::iceoryx_posh:iceoryx_posh"
                      "iceoryx_hoofs::iceoryx_hoofs:iceoryx_hoofs"
                      "iceoryx_hoofs::iceoryx_platform:iceoryx_platform")
        string(REPLACE ":" ";" _pair_list "${_iox_pair}")
        list(GET _pair_list 0 _iox_target)
        list(GET _pair_list 1 _iox_lib)
        if(TARGET ${_iox_target})
            list(APPEND CYCLONEDDS_SHM_LIBRARIES ${_iox_target})
        elseif(EXISTS "${ICEORYX_PREFIX}/lib/lib${_iox_lib}${CMAKE_SHARED_LIBRARY_SUFFIX}" OR
               EXISTS "${ICEORYX_PREFIX}/lib/lib${_iox_lib}.a")
            list(APPEND CYCLONEDDS_SHM_LIBRARIES ${_iox_lib})
        endif()
    endforeach()

    set(DDS_LIBRARIES ddsc ddscxx ${CYCLONEDDS_SHM_LIBRARIES} CACHE INTERNAL "DDS link libraries")

    # Cyclone DDS only apps
    add_subdirectory(ffmpeg_image_transport_msgs)
    add_subdirectory(h265_image_transport)

    # Common apps
    add_subdirectory(lwrcl_example)

    if(NOT ${CMAKE_SYSTEM_NAME} STREQUAL "QNX")
        add_subdirectory(ROSTypeImagePubSubEdge)
        add_subdirectory(ROSTypeImagePubSubMono)
        add_subdirectory(ROSTypeImagePubSubExecutor)
    endif()

    add_subdirectory(ROSCustomTypeImagePubSub)

    # ROS 2 .msg auto-conversion demo
    add_subdirectory(ros_msg_example)
    add_subdirectory(ros_msg_mixed_example)

    # Advanced examples
    add_subdirectory(advanced)

elseif(DDS_BACKEND STREQUAL "rtidds")
    set(LWRCL_INSTALL_PREFIX "$ENV{LWRCL_PREFIX}" CACHE PATH "LWRCL install prefix")
    if(NOT LWRCL_INSTALL_PREFIX)
        set(LWRCL_INSTALL_PREFIX /opt/rtidds-libs CACHE PATH "LWRCL install prefix" FORCE)
    endif()
    set(NDDSHOME "$ENV{NDDSHOME}" CACHE PATH "RTI Connext DDS installation")
    set(CONNEXTDDS_ARCH "$ENV{CONNEXTDDS_ARCH}" CACHE STRING "RTI Connext target architecture")
    if(NOT NDDSHOME OR NOT CONNEXTDDS_ARCH)
        message(FATAL_ERROR "Source an RTI rtisetenv script before building the rtidds backend")
    endif()
    include_directories(SYSTEM ${NDDSHOME}/include ${NDDSHOME}/include/ndds ${NDDSHOME}/include/ndds/hpp)
    add_compile_definitions(RTI_UNIX)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        add_compile_definitions(RTI_LINUX)
    endif()
    include_directories(${LWRCL_INSTALL_PREFIX}/include)
    link_directories(${NDDSHOME}/lib/${CONNEXTDDS_ARCH} ${LWRCL_INSTALL_PREFIX}/lib)
    set(DDS_LIBRARIES nddsmetp nddscpp2 nddsc nddscore dl m pthread rt CACHE INTERNAL "DDS link libraries")

    add_subdirectory(lwrcl_example)

elseif(DDS_BACKEND STREQUAL "vsomeip")
    if(${CMAKE_SYSTEM_NAME} STREQUAL "QNX")
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/qnx/vsomeip-libs)
        set(DDS_PREFIX_DEFAULT /opt/qnx/cyclonedds)
        set(VSOMEIP_PREFIX_DEFAULT /opt/qnx/vsomeip)
    else()
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/vsomeip-libs)
        set(DDS_PREFIX_DEFAULT /opt/cyclonedds)
        set(VSOMEIP_PREFIX_DEFAULT /opt/vsomeip)
    endif()

    set(LWRCL_INSTALL_PREFIX "$ENV{LWRCL_PREFIX}" CACHE PATH "LWRCL install prefix")
    if(NOT LWRCL_INSTALL_PREFIX)
        set(LWRCL_INSTALL_PREFIX "${LWRCL_INSTALL_PREFIX_DEFAULT}" CACHE PATH "LWRCL install prefix" FORCE)
    endif()
    set(DDS_PREFIX "$ENV{DDS_PREFIX}" CACHE PATH "CycloneDDS install prefix (idlc tool only)")
    if(NOT DDS_PREFIX)
        set(DDS_PREFIX "${DDS_PREFIX_DEFAULT}" CACHE PATH "CycloneDDS install prefix (idlc tool only)" FORCE)
    endif()
    set(VSOMEIP_PREFIX "$ENV{VSOMEIP_PREFIX}" CACHE PATH "vsomeip install prefix")
    if(NOT VSOMEIP_PREFIX)
        set(VSOMEIP_PREFIX "${VSOMEIP_PREFIX_DEFAULT}" CACHE PATH "vsomeip install prefix" FORCE)
    endif()

    include_directories(SYSTEM ${VSOMEIP_PREFIX}/include)
    include_directories(${LWRCL_INSTALL_PREFIX}/include)
    link_directories(${LWRCL_INSTALL_PREFIX}/lib)
    link_directories(${VSOMEIP_PREFIX}/lib)

    set(DDS_LIBRARIES vsomeip3 lwrcl_cdr CACHE INTERNAL "Transport + CDR link libraries")

    # Common apps
    add_subdirectory(lwrcl_example)

    if(NOT ${CMAKE_SYSTEM_NAME} STREQUAL "QNX")
        add_subdirectory(ROSTypeImagePubSubEdge)
        add_subdirectory(ROSTypeImagePubSubMono)
        add_subdirectory(ROSTypeImagePubSubExecutor)
    endif()

    add_subdirectory(ROSCustomTypeImagePubSub)

    # ROS 2 .msg auto-conversion demo
    add_subdirectory(ros_msg_example)
    add_subdirectory(ros_msg_mixed_example)

    # Advanced examples
    add_subdirectory(advanced)

elseif(DDS_BACKEND STREQUAL "zenoh")
    if(${CMAKE_SYSTEM_NAME} STREQUAL "QNX")
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/qnx/zenoh-libs)
        set(DDS_PREFIX_DEFAULT /opt/qnx/cyclonedds)
        set(ZENOH_PREFIX_DEFAULT /opt/qnx/zenoh)
    else()
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/zenoh-libs)
        set(DDS_PREFIX_DEFAULT /opt/cyclonedds)
        set(ZENOH_PREFIX_DEFAULT /opt/zenoh)
    endif()

    set(LWRCL_INSTALL_PREFIX "$ENV{LWRCL_PREFIX}" CACHE PATH "LWRCL install prefix")
    if(NOT LWRCL_INSTALL_PREFIX)
        set(LWRCL_INSTALL_PREFIX "${LWRCL_INSTALL_PREFIX_DEFAULT}" CACHE PATH "LWRCL install prefix" FORCE)
    endif()
    set(DDS_PREFIX "$ENV{DDS_PREFIX}" CACHE PATH "CycloneDDS install prefix (idlc tool only)")
    if(NOT DDS_PREFIX)
        set(DDS_PREFIX "${DDS_PREFIX_DEFAULT}" CACHE PATH "CycloneDDS install prefix (idlc tool only)" FORCE)
    endif()
    set(ZENOH_PREFIX "$ENV{ZENOH_PREFIX}" CACHE PATH "zenoh install prefix")
    if(NOT ZENOH_PREFIX)
        set(ZENOH_PREFIX "${ZENOH_PREFIX_DEFAULT}" CACHE PATH "zenoh install prefix" FORCE)
    endif()

    list(APPEND CMAKE_PREFIX_PATH "${ZENOH_PREFIX}/lib/cmake")
    find_package(zenohc REQUIRED)
    find_package(zenohcxx REQUIRED)

    include_directories(SYSTEM ${ZENOH_PREFIX}/include)
    include_directories(${LWRCL_INSTALL_PREFIX}/include)
    link_directories(${LWRCL_INSTALL_PREFIX}/lib)
    link_directories(${ZENOH_PREFIX}/lib)

    # rclcpp.hpp includes the generated rcl_interfaces messages (parameter API).
    set(DDS_LIBRARIES zenohcxx::zenohc lwrcl_cdr CACHE INTERNAL "Transport + CDR link libraries")

    add_subdirectory(lwrcl_example)

    # Android builds only the core examples (no OpenCV / host tool deps).
    if(NOT ANDROID)
    if(NOT ${CMAKE_SYSTEM_NAME} STREQUAL "QNX")
        add_subdirectory(ROSTypeImagePubSubEdge)
        add_subdirectory(ROSTypeImagePubSubMono)
        add_subdirectory(ROSTypeImagePubSubExecutor)
    endif()

    add_subdirectory(ROSCustomTypeImagePubSub)
    add_subdirectory(ros_msg_example)
    add_subdirectory(ros_msg_mixed_example)
    endif()

    if(LWRCL_BUILD_ADVANCED)
        add_subdirectory(advanced)
    endif()

elseif(DDS_BACKEND STREQUAL "adaptive-autosar")
    if(${CMAKE_SYSTEM_NAME} STREQUAL "QNX")
        set(AUTOSAR_QNX_ARCH_DEFAULT "aarch64le")
        if(DEFINED ENV{AUTOSAR_QNX_ARCH} AND NOT "$ENV{AUTOSAR_QNX_ARCH}" STREQUAL "")
            set(AUTOSAR_QNX_ARCH_DEFAULT "$ENV{AUTOSAR_QNX_ARCH}")
        elseif(${CMAKE_SYSTEM_PROCESSOR} STREQUAL "x86_64")
            set(AUTOSAR_QNX_ARCH_DEFAULT "x86_64")
        endif()
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/qnx/autosar-ap-libs)
        set(AUTOSAR_AP_PREFIX_DEFAULT /opt/qnx/autosar-ap/${AUTOSAR_QNX_ARCH_DEFAULT})
        set(DDS_PREFIX_DEFAULT /opt/qnx/cyclonedds)
        set(VSOMEIP_PREFIX_DEFAULT /opt/qnx/vsomeip)
        set(ICEORYX_PREFIX_DEFAULT /opt/qnx/iceoryx)
    else()
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/autosar-ap-libs)
        set(AUTOSAR_AP_PREFIX_DEFAULT /opt/autosar-ap)
        set(DDS_PREFIX_DEFAULT /opt/cyclonedds)
        set(VSOMEIP_PREFIX_DEFAULT /opt/vsomeip)
        set(ICEORYX_PREFIX_DEFAULT /opt/iceoryx)
    endif()

    set(LWRCL_INSTALL_PREFIX "$ENV{LWRCL_PREFIX}" CACHE PATH "LWRCL install prefix")
    if(NOT LWRCL_INSTALL_PREFIX)
        set(LWRCL_INSTALL_PREFIX "${LWRCL_INSTALL_PREFIX_DEFAULT}" CACHE PATH "LWRCL install prefix" FORCE)
    endif()
    set(AUTOSAR_AP_PREFIX "$ENV{AUTOSAR_AP_PREFIX}" CACHE PATH "Adaptive AUTOSAR AP install prefix")
    if(NOT AUTOSAR_AP_PREFIX)
        set(AUTOSAR_AP_PREFIX "${AUTOSAR_AP_PREFIX_DEFAULT}" CACHE PATH "Adaptive AUTOSAR AP install prefix" FORCE)
    endif()
    set(DDS_PREFIX "$ENV{DDS_PREFIX}" CACHE PATH "CycloneDDS install prefix (transitive dep)")
    if(NOT DDS_PREFIX)
        set(DDS_PREFIX "${DDS_PREFIX_DEFAULT}" CACHE PATH "CycloneDDS install prefix (transitive dep)" FORCE)
    endif()
    set(VSOMEIP_PREFIX "$ENV{VSOMEIP_PREFIX}" CACHE PATH "vsomeip install prefix (transitive dep)")
    if(NOT VSOMEIP_PREFIX)
        set(VSOMEIP_PREFIX "${VSOMEIP_PREFIX_DEFAULT}" CACHE PATH "vsomeip install prefix (transitive dep)" FORCE)
    endif()
    set(AUTOSAR_GENERATED_PROXY_SKELETON_DIR "${AUTOSAR_GENERATED_PROXY_SKELETON_DIR}" CACHE PATH "Generated Adaptive AUTOSAR proxy/skeleton header directory")

    list(APPEND CMAKE_PREFIX_PATH "${AUTOSAR_AP_PREFIX}/lib/cmake/AdaptiveAutosarAP")
    list(APPEND CMAKE_PREFIX_PATH "${DDS_PREFIX}/lib/cmake")
    find_package(AdaptiveAutosarAP REQUIRED)

    set(ICEORYX_PREFIX "$ENV{ICEORYX_PREFIX}" CACHE PATH "iceoryx install prefix")
    if(NOT ICEORYX_PREFIX)
        set(ICEORYX_PREFIX "${ICEORYX_PREFIX_DEFAULT}")
    endif()
    if(EXISTS "${ICEORYX_PREFIX}/lib/cmake")
        list(APPEND CMAKE_PREFIX_PATH "${ICEORYX_PREFIX}/lib/cmake")
        find_package(iceoryx_hoofs QUIET)
        find_package(iceoryx_posh QUIET)
        find_package(iceoryx_binding_c QUIET)
    endif()
    file(GLOB ICEORYX_INCLUDE_DIRS "${ICEORYX_PREFIX}/include/iceoryx/v*")
    foreach(dir ${ICEORYX_INCLUDE_DIRS})
        include_directories(${dir})
    endforeach()

    include_directories(${AUTOSAR_AP_PREFIX}/include)
    include_directories(SYSTEM ${DDS_PREFIX}/include)
    include_directories(SYSTEM ${DDS_PREFIX}/include/ddscxx)
    if(EXISTS "${VSOMEIP_PREFIX}/include")
        include_directories(AFTER SYSTEM ${VSOMEIP_PREFIX}/include)
    endif()
    include_directories(${LWRCL_INSTALL_PREFIX}/include)
    if(NOT AUTOSAR_GENERATED_PROXY_SKELETON_DIR OR
       NOT EXISTS "${AUTOSAR_GENERATED_PROXY_SKELETON_DIR}/lwrcl_autosar_proxy_skeleton.hpp")
        message(FATAL_ERROR
            "Adaptive AUTOSAR requires generated proxy/skeleton header: "
            "${AUTOSAR_GENERATED_PROXY_SKELETON_DIR}/lwrcl_autosar_proxy_skeleton.hpp")
    endif()
    include_directories(BEFORE ${AUTOSAR_GENERATED_PROXY_SKELETON_DIR})
    link_directories(${LWRCL_INSTALL_PREFIX}/lib)
    link_directories(${AUTOSAR_AP_PREFIX}/lib)
    link_directories(${DDS_PREFIX}/lib)

    set(AUTOSAR_OPTIONAL_VSOMEIP "")
    if(EXISTS "${VSOMEIP_PREFIX}/lib")
        link_directories(${VSOMEIP_PREFIX}/lib)
        if(EXISTS "${VSOMEIP_PREFIX}/lib/libvsomeip3${CMAKE_SHARED_LIBRARY_SUFFIX}" OR
           EXISTS "${VSOMEIP_PREFIX}/lib/libvsomeip3.a")
            set(AUTOSAR_OPTIONAL_VSOMEIP vsomeip3)
        endif()
    endif()

    add_compile_definitions(ARA_COM_USE_CYCLONEDDS=1)

    set(DDS_LIBRARIES AdaptiveAutosarAP::ara_com ddsc ddscxx ${AUTOSAR_OPTIONAL_VSOMEIP} CACHE INTERNAL "DDS link libraries")

    # Common apps
    add_subdirectory(lwrcl_example)

    if(NOT ${CMAKE_SYSTEM_NAME} STREQUAL "QNX")
        add_subdirectory(ROSTypeImagePubSubEdge)
        add_subdirectory(ROSTypeImagePubSubMono)
        add_subdirectory(ROSTypeImagePubSubExecutor)
    endif()

    add_subdirectory(ROSCustomTypeImagePubSub)

    # ROS 2 .msg auto-conversion demo
    add_subdirectory(ros_msg_example)
    add_subdirectory(ros_msg_mixed_example)

    # Advanced examples
    add_subdirectory(advanced)

else()
    message(FATAL_ERROR "Unknown DDS_BACKEND: ${DDS_BACKEND}. Use 'fastdds', 'cyclonedds', 'rtidds', 'vsomeip', 'zenoh', or 'adaptive-autosar'.")
endif()
