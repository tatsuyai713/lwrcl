cmake_minimum_required(VERSION 3.16.3)
project(libraries)

set(DDS_BACKEND "fastdds" CACHE STRING "DDS backend to use")
set_property(CACHE DDS_BACKEND PROPERTY STRINGS "fastdds" "cyclonedds" "rtidds" "vsomeip" "zenoh" "adaptive-autosar")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(APPLE)
    set(CMAKE_MACOSX_RPATH ON)
    set(CMAKE_BUILD_WITH_INSTALL_RPATH OFF)
    list(APPEND CMAKE_INSTALL_RPATH
        /opt/fast-dds/lib
        /opt/fast-dds-libs/lib
        /opt/cyclonedds/lib
        /opt/cyclonedds-libs/lib
        /opt/vsomeip/lib
        /opt/vsomeip-libs/lib
        /opt/autosar-ap-libs/lib)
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
        if(EXISTS /opt/qnx/fast-dds/aarch64le/usr/include)
            set(LWRCL_FASTDDS_INCLUDE_EXTRA_DEFAULT /opt/qnx/fast-dds/aarch64le/usr/include)
        else()
            set(LWRCL_FASTDDS_INCLUDE_EXTRA_DEFAULT /opt/qnx/fast-dds/usr/include)
        endif()
    else()
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/fast-dds-libs)
        set(LWRCL_FASTDDS_INCLUDE_EXTRA_DEFAULT "")
    endif()

    set(LWRCL_INSTALL_PREFIX "${LWRCL_INSTALL_PREFIX_DEFAULT}" CACHE PATH "LWRCL install prefix")
    set(LWRCL_FASTDDS_INCLUDE_EXTRA "${LWRCL_FASTDDS_INCLUDE_EXTRA_DEFAULT}" CACHE PATH "Extra include dir")

    set(ROS_DATA_TYPES_INCLUDE_PATH ${LWRCL_INSTALL_PREFIX}/include)
    if(LWRCL_FASTDDS_INCLUDE_EXTRA)
        include_directories(${LWRCL_FASTDDS_INCLUDE_EXTRA})
    endif()
    include_directories(${LWRCL_INSTALL_PREFIX}/include
                        ${LWRCL_INSTALL_PREFIX}/include/optionparser)
    link_directories(${LWRCL_INSTALL_PREFIX}/lib)

    if(APPLE)
        list(APPEND CMAKE_INSTALL_RPATH "${LWRCL_INSTALL_PREFIX}/lib")
    endif()

    add_subdirectory(src/domain_participant_counter)

elseif(DDS_BACKEND STREQUAL "cyclonedds")
    if(${CMAKE_SYSTEM_NAME} STREQUAL "QNX")
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/qnx/cyclonedds-libs)
        set(DDS_PREFIX_DEFAULT /opt/qnx/cyclonedds)
    else()
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/cyclonedds-libs)
        set(DDS_PREFIX_DEFAULT /opt/cyclonedds)
    endif()

    set(LWRCL_INSTALL_PREFIX "${LWRCL_INSTALL_PREFIX_DEFAULT}" CACHE PATH "LWRCL install prefix")
    set(DDS_PREFIX "${DDS_PREFIX_DEFAULT}" CACHE PATH "DDS install prefix")

    include_directories(${DDS_PREFIX}/include)
    include_directories(${DDS_PREFIX}/include/ddscxx)
    include_directories(${LWRCL_INSTALL_PREFIX}/include)
    link_directories(${LWRCL_INSTALL_PREFIX}/lib)
    link_directories(${DDS_PREFIX}/lib)

elseif(DDS_BACKEND STREQUAL "rtidds")
    set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/rtidds-libs)
    set(LWRCL_INSTALL_PREFIX "${LWRCL_INSTALL_PREFIX_DEFAULT}" CACHE PATH "LWRCL install prefix")
    include_directories(${LWRCL_INSTALL_PREFIX}/include)
    link_directories(${LWRCL_INSTALL_PREFIX}/lib)

elseif(DDS_BACKEND STREQUAL "vsomeip")
    if(${CMAKE_SYSTEM_NAME} STREQUAL "QNX")
        set(VSOMEIP_PREFIX_DEFAULT /opt/qnx/vsomeip)
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/qnx/vsomeip-libs)
    else()
        set(VSOMEIP_PREFIX_DEFAULT /opt/vsomeip)
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/vsomeip-libs)
    endif()
    set(VSOMEIP_PREFIX "${VSOMEIP_PREFIX_DEFAULT}" CACHE PATH "vsomeip install prefix")
    set(LWRCL_INSTALL_PREFIX "${LWRCL_INSTALL_PREFIX_DEFAULT}" CACHE PATH "LWRCL install prefix")

    include_directories(${VSOMEIP_PREFIX}/include)
    include_directories(${LWRCL_INSTALL_PREFIX}/include)
    link_directories(${LWRCL_INSTALL_PREFIX}/lib)
    link_directories(${VSOMEIP_PREFIX}/lib)

elseif(DDS_BACKEND STREQUAL "zenoh")
    if(${CMAKE_SYSTEM_NAME} STREQUAL "QNX")
        set(ZENOH_PREFIX_DEFAULT /opt/qnx/zenoh)
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/qnx/zenoh-libs)
    else()
        set(ZENOH_PREFIX_DEFAULT /opt/zenoh)
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/zenoh-libs)
    endif()
    set(ZENOH_PREFIX "${ZENOH_PREFIX_DEFAULT}" CACHE PATH "zenoh install prefix")
    set(LWRCL_INSTALL_PREFIX "${LWRCL_INSTALL_PREFIX_DEFAULT}" CACHE PATH "LWRCL install prefix")

    include_directories(${ZENOH_PREFIX}/include)
    include_directories(${LWRCL_INSTALL_PREFIX}/include)
    link_directories(${LWRCL_INSTALL_PREFIX}/lib)
    link_directories(${ZENOH_PREFIX}/lib)

elseif(DDS_BACKEND STREQUAL "adaptive-autosar")
    if(${CMAKE_SYSTEM_NAME} STREQUAL "QNX")
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/qnx/autosar-ap-libs)
    else()
        set(LWRCL_INSTALL_PREFIX_DEFAULT /opt/autosar-ap-libs)
    endif()
    set(LWRCL_INSTALL_PREFIX "${LWRCL_INSTALL_PREFIX_DEFAULT}" CACHE PATH "LWRCL install prefix")
    include_directories(${LWRCL_INSTALL_PREFIX}/include)
    link_directories(${LWRCL_INSTALL_PREFIX}/lib)

else()
    message(FATAL_ERROR "Unknown DDS_BACKEND: ${DDS_BACKEND}. Use 'fastdds', 'cyclonedds', 'rtidds', 'vsomeip', or 'adaptive-autosar'.")
endif()

add_subdirectory(src/yaml-cpp)
