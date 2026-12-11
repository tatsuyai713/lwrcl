# QNX SDP 8.0 cross-compilation toolchain file
if(NOT DEFINED QNX_ARCH OR "${QNX_ARCH}" STREQUAL "")
  set(QNX_ARCH "aarch64le" CACHE STRING "QNX target architecture (aarch64le or x86_64)")
endif()

if("${QNX_ARCH}" STREQUAL "x86_64")
  set(CMAKE_SYSTEM_PROCESSOR x86_64)
  set(arch gcc_ntox86_64)
  set(ARCH_NAME x86_64)
  set(OBJCOPY_COMMAND x86_64-pc-nto-qnx8.0.0-objcopy)
  set(STRIP_COMMAND x86_64-pc-nto-qnx8.0.0-strip)
else()
  set(CMAKE_SYSTEM_PROCESSOR aarch64)
  set(arch gcc_ntoaarch64le)
  set(ARCH_NAME aarch64le)
  set(OBJCOPY_COMMAND aarch64-unknown-nto-qnx8.0.0-objcopy)
  set(STRIP_COMMAND aarch64-unknown-nto-qnx8.0.0-strip)
endif()

set(CMAKE_SYSTEM_NAME QNX)
set(BUILD_WITH_QNX YES)

set(CMAKE_C_COMPILER qcc)
set(CMAKE_C_COMPILER_TARGET ${arch})
set(CMAKE_CXX_COMPILER q++)
set(CMAKE_CXX_COMPILER_TARGET ${arch})

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# GNU extensions are needed for QNX POSIX/GNU system headers
set(CMAKE_CXX_EXTENSIONS ON)

add_compile_options(-Wall -Wextra -Wpedantic)
add_compile_options(-fstack-protector-strong)
add_compile_definitions(_FORTIFY_SOURCE=2)
add_compile_definitions(_QNX_SOURCE)

set(CMAKE_C_FLAGS_DEBUG "-g")
set(CMAKE_C_FLAGS_MINSIZEREL "-Os -DNDEBUG")
set(CMAKE_C_FLAGS_RELEASE "-O2 -DNDEBUG")
set(CMAKE_C_FLAGS_RELWITHDEBINFO "-O2 -g")
set(CMAKE_CXX_FLAGS_DEBUG "-g -D_DEBUG")
set(CMAKE_CXX_FLAGS_MINSIZEREL "-Os -DNDEBUG")
set(CMAKE_CXX_FLAGS_RELEASE "-O2 -DNDEBUG")
set(CMAKE_CXX_FLAGS_RELWITHDEBINFO "-O2 -g")

if("${ARCH_NAME}" STREQUAL "x86_64")
  option(ENABLE_LIBSTDCXX "Enable build with libstdc++ (default=off=libc++)" ON)
  option(ENABLE_QNX_IOSOCK "Enable QNX io-sock (libsocket.so.4)" OFF)
else()
  option(ENABLE_LIBSTDCXX "Enable build with libstdc++ (default=off=libc++)" OFF)
  option(ENABLE_QNX_IOSOCK "Enable QNX io-sock (libsocket.so.4)" ON)
endif()

if(ENABLE_LIBSTDCXX)
  add_compile_options(-Y_gpp)
  add_link_options(-Y_gpp)
endif()

set(PLATFORM_QNX ON)
add_definitions(-DPLATFORM_QNX)
set(GUID_LIBUUID ON)
add_definitions(-DGUID_LIBUUID)

if("${CMAKE_SYSTEM_NAME}" STREQUAL "QNX")
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -DIFM_TOKEN=0x00000040 -DIFM_FDDI=0x00000060")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -DIFM_TOKEN=0x00000040 -DIFM_FDDI=0x00000060")
  add_definitions(-DNO_MCAST_SUPPORT)
endif()

add_compile_options(
  -Wno-error=pedantic
  -Wno-error=sign-compare
  -Wno-error=unused-variable
  -Wno-error=format
  -Wno-error=maybe-uninitialized
  -Wno-error=non-virtual-dtor
)
