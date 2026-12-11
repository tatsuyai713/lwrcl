cmake_minimum_required(VERSION 3.16.3)
project(data_types)

set(DDS_BACKEND "fastdds" CACHE STRING "DDS backend to use")
set_property(CACHE DDS_BACKEND PROPERTY STRINGS "fastdds" "cyclonedds" "rtidds" "vsomeip" "zenoh" "adaptive-autosar")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(APPLE)
    set(CMAKE_MACOSX_RPATH ON)
    set(CMAKE_BUILD_WITH_INSTALL_RPATH OFF)
    set(LWRCL_ALLOW_MULTIPLE_DEFINITION_LINK_FLAG "")
    list(APPEND CMAKE_INSTALL_RPATH
        /opt/fast-dds/lib
        /opt/fast-dds-libs/lib
        /opt/cyclonedds/lib
        /opt/cyclonedds-libs/lib
        /opt/vsomeip/lib
        /opt/vsomeip-libs/lib
        /opt/autosar-ap-libs/lib)
else()
    set(LWRCL_ALLOW_MULTIPLE_DEFINITION_LINK_FLAG "")
endif()

find_package(Threads REQUIRED)
link_libraries(Threads::Threads)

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

    set(LWRCL_INSTALL_PREFIX "${LWRCL_INSTALL_PREFIX_DEFAULT}" CACHE PATH "LWRCL install prefix")

    set(ROS_DATA_TYPES_INCLUDE_PATH ${LWRCL_INSTALL_PREFIX}/include)
    include_directories(AFTER
                        ${LWRCL_INSTALL_PREFIX}/include
                        ${LWRCL_INSTALL_PREFIX}/include/optionparser)
    link_directories(${LWRCL_INSTALL_PREFIX}/lib)

    if(APPLE)
        list(APPEND CMAKE_INSTALL_RPATH "${LWRCL_INSTALL_PREFIX}/lib")
    endif()

    add_subdirectory(src/ros-data-types-for-fastdds)

elseif(DDS_BACKEND STREQUAL "cyclonedds")
    if(${CMAKE_SYSTEM_NAME} STREQUAL "QNX")
        set(ICEORYX_PREFIX_DEFAULT /opt/qnx/iceoryx)
    else()
        set(ICEORYX_PREFIX_DEFAULT /opt/iceoryx)
    endif()
    set(ICEORYX_PREFIX "$ENV{ICEORYX_PREFIX}" CACHE PATH "iceoryx install prefix")
    if(NOT ICEORYX_PREFIX)
        set(ICEORYX_PREFIX "${ICEORYX_PREFIX_DEFAULT}" CACHE PATH "iceoryx install prefix" FORCE)
    endif()
    if(EXISTS "${ICEORYX_PREFIX}/lib/cmake")
        list(APPEND CMAKE_PREFIX_PATH "${ICEORYX_PREFIX}/lib/cmake")
        find_package(iceoryx_hoofs QUIET)
        find_package(iceoryx_posh QUIET)
        find_package(iceoryx_binding_c QUIET)
    endif()
    add_subdirectory(src/ros-data-types-cyclonedds/src)

elseif(DDS_BACKEND STREQUAL "rtidds")
    if(${CMAKE_SYSTEM_NAME} STREQUAL "QNX")
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/qnx/rtidds-libs)
    else()
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/rtidds-libs)
    endif()
    set(LWRCL_INSTALL_PREFIX "${LWRCL_INSTALL_PREFIX_DEFAULT}" CACHE PATH "LWRCL install prefix")
    include_directories(${LWRCL_INSTALL_PREFIX}/include)
    link_directories(${LWRCL_INSTALL_PREFIX}/lib)
    add_subdirectory(src/ros-data-types-for-rtidds)

elseif(DDS_BACKEND STREQUAL "vsomeip" OR DDS_BACKEND STREQUAL "zenoh")
    add_subdirectory(src/ros-data-types-cyclonedds/src)

elseif(DDS_BACKEND STREQUAL "adaptive-autosar")
    if(${CMAKE_SYSTEM_NAME} STREQUAL "QNX")
        set(ICEORYX_PREFIX_DEFAULT /opt/qnx/iceoryx)
    else()
        set(ICEORYX_PREFIX_DEFAULT /opt/iceoryx)
    endif()
    set(ICEORYX_PREFIX "$ENV{ICEORYX_PREFIX}" CACHE PATH "iceoryx install prefix")
    if(NOT ICEORYX_PREFIX)
        set(ICEORYX_PREFIX "${ICEORYX_PREFIX_DEFAULT}" CACHE PATH "iceoryx install prefix" FORCE)
    endif()
    if(EXISTS "${ICEORYX_PREFIX}/lib/cmake")
        list(APPEND CMAKE_PREFIX_PATH "${ICEORYX_PREFIX}/lib/cmake")
        find_package(iceoryx_hoofs QUIET)
        find_package(iceoryx_posh QUIET)
        find_package(iceoryx_binding_c QUIET)
    endif()
    add_subdirectory(src/ros-data-types-cyclonedds/src)

else()
    message(FATAL_ERROR "Unknown DDS_BACKEND: ${DDS_BACKEND}. Use 'fastdds', 'cyclonedds', 'rtidds', 'vsomeip', or 'adaptive-autosar'.")
endif()
