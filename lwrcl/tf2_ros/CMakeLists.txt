cmake_minimum_required(VERSION 3.16.3)
project(tf2_ros)

# tf2_ros library (includes StaticTransformBroadcaster so users only need to link tf2_ros)
add_library(${PROJECT_NAME} SHARED
  src/buffer.cpp
  src/transform_listener.cpp
  src/transform_broadcaster.cpp
  src/static_transform_broadcaster.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../tf2/include>"
  "$<INSTALL_INTERFACE:include>"
)

target_link_libraries(${PROJECT_NAME} PUBLIC
  lwrcl
  tf2
  ${DDS_LIBRARIES}
)

target_compile_definitions(${PROJECT_NAME} PRIVATE
  "TF2_ROS_BUILDING_DLL"
  "STATIC_TRANSFORM_BROADCASTER_BUILDING_DLL"
)

# static_transform_broadcaster_node library
add_library(static_transform_broadcaster_node SHARED
  src/static_transform_broadcaster_node.cpp
)

target_compile_definitions(static_transform_broadcaster_node PRIVATE
  "STATIC_TRANSFORM_BROADCASTER_BUILDING_DLL"
)

target_include_directories(static_transform_broadcaster_node PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>"
)

target_link_libraries(static_transform_broadcaster_node PUBLIC
  ${PROJECT_NAME}
)

# static_transform_publisher executable
add_executable(static_transform_publisher
  src/static_transform_broadcaster_program.cpp
)
target_link_libraries(static_transform_publisher PRIVATE
  static_transform_broadcaster_node
)

# tf2_echo executable
add_executable(tf2_echo
  src/tf2_echo.cpp
)
target_link_libraries(tf2_echo PRIVATE
  ${PROJECT_NAME}
)

# tf2_monitor executable
add_executable(tf2_monitor
  src/tf2_monitor.cpp
)
target_link_libraries(tf2_monitor PRIVATE
  ${PROJECT_NAME}
)

# Install rules (relative paths so DESTDIR and --prefix work properly)
install(TARGETS ${PROJECT_NAME} static_transform_broadcaster_node
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS static_transform_publisher tf2_echo tf2_monitor
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/tf2_ros DESTINATION include)
