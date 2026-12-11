cmake_minimum_required(VERSION 3.16.3)
project(tf2 VERSION 1 LANGUAGES CXX)

add_library(tf2 SHARED
  src/cache.cpp
  src/buffer_core.cpp
  src/static_cache.cpp
  src/time.cpp
)

target_include_directories(tf2 PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>"
)

target_link_libraries(tf2 PUBLIC
  builtin_interfaces
  std_msgs
  geometry_msgs
  tf2_msgs
  ${DDS_LIBRARIES}
)

# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(tf2 PRIVATE "TF2_BUILDING_DLL")

install(TARGETS tf2 EXPORT export_tf2
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/tf2 DESTINATION include)
install(DIRECTORY include/rcutils DESTINATION include)
