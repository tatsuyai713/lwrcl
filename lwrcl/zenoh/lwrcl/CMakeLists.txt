cmake_minimum_required(VERSION 3.16.3)
project(lwrcl)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(${PROJECT_NAME} SHARED
  src/${PROJECT_NAME}.cpp
  ../../common/src/common_runtime.cpp
)
target_include_directories(${PROJECT_NAME} BEFORE PUBLIC
  include
  ../../common/include
)

target_link_libraries(${PROJECT_NAME} PUBLIC ${DDS_LIBRARIES} yaml-cpp)
# The parameter API uses the generated rcl_interfaces messages (rclcpp.hpp includes them).
target_link_libraries(${PROJECT_NAME} PUBLIC rcl_interfaces)
# rosgraph_msgs/Clock for simulation time (use_sim_time).
target_link_libraries(${PROJECT_NAME} PRIVATE rosgraph_msgs builtin_interfaces)

install(TARGETS ${PROJECT_NAME}
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin)

install(FILES
  include/lwrcl.hpp
  include/zenoh_header.hpp
  include/zenoh_type_hash.hpp
  include/zenoh_generic.hpp
  include/generic_endpoints.inc
  include/publisher.hpp
  include/subscription.hpp
  DESTINATION include)

install(DIRECTORY ../../common/include/ DESTINATION include)
