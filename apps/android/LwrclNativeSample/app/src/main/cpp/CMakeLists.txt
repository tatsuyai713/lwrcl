cmake_minimum_required(VERSION 3.18)
project(lwrcl_native_sample LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(LWRCL_BACKEND "zenoh" CACHE STRING "lwrcl backend: zenoh or fastdds")
set(LWRCL_ANDROID_ROOT "/opt/android" CACHE PATH "Root of the lwrcl Android installs")
set(LWRCL_PREFIX "${LWRCL_ANDROID_ROOT}/${LWRCL_BACKEND}/${ANDROID_ABI}")

if(NOT EXISTS "${LWRCL_PREFIX}/lib/liblwrcl.so")
    message(FATAL_ERROR
        "lwrcl for Android not found in ${LWRCL_PREFIX}.\n"
        "Build it first: ANDROID_ABI=${ANDROID_ABI} ./build_all_android.sh ${LWRCL_BACKEND}")
endif()

# Every shared library of the lwrcl prefix becomes an IMPORTED target, so the
# app can use any message package (std_msgs, geometry_msgs, ...) directly.
file(GLOB LWRCL_SHARED_LIBS "${LWRCL_PREFIX}/lib/*.so")
set(LWRCL_IMPORTED_LIBS "")
foreach(lib_path IN LISTS LWRCL_SHARED_LIBS)
    get_filename_component(lib_name "${lib_path}" NAME_WE)
    set(target "lwrcl_prebuilt_${lib_name}")
    add_library(${target} SHARED IMPORTED)
    set_target_properties(${target} PROPERTIES IMPORTED_LOCATION "${lib_path}")
    list(APPEND LWRCL_IMPORTED_LIBS ${target})
endforeach()

add_library(native_app_glue STATIC
    ${ANDROID_NDK}/sources/android/native_app_glue/android_native_app_glue.c)
target_include_directories(native_app_glue PUBLIC
    ${ANDROID_NDK}/sources/android/native_app_glue)

add_library(lwrcl_native_sample SHARED
    main.cpp
    android_platform.cpp)

target_include_directories(lwrcl_native_sample PRIVATE
    ${LWRCL_PREFIX}/include)

if(LWRCL_BACKEND STREQUAL "zenoh")
    target_compile_definitions(lwrcl_native_sample PRIVATE ZENOHCXX_ZENOHC)
elseif(LWRCL_BACKEND STREQUAL "fastdds")
    target_include_directories(lwrcl_native_sample PRIVATE
        ${LWRCL_PREFIX}/include/optionparser)
else()
    message(FATAL_ERROR "Unsupported LWRCL_BACKEND: ${LWRCL_BACKEND}")
endif()

# NativeActivity looks up ANativeActivity_onCreate in our library.
target_link_options(lwrcl_native_sample PRIVATE "-uANativeActivity_onCreate")

target_link_libraries(lwrcl_native_sample PRIVATE
    native_app_glue
    ${LWRCL_IMPORTED_LIBS}
    android
    log)
