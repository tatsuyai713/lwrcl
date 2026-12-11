cmake_minimum_required(VERSION 3.16.3)
project(lwrcl)

add_library(${PROJECT_NAME} SHARED
  src/${PROJECT_NAME}.cpp
  ../../common/src/common_runtime.cpp
)
target_include_directories(${PROJECT_NAME} BEFORE PUBLIC
  include
  ../../common/include
)

target_link_libraries(${PROJECT_NAME} PUBLIC ${DDS_LIBRARIES} yaml-cpp)
# rosgraph_msgs/Clock for simulation time (use_sim_time).
target_link_libraries(${PROJECT_NAME} PRIVATE rosgraph_msgs builtin_interfaces)

# Install targets
install(TARGETS ${PROJECT_NAME}
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin)

# Install headers
install(FILES
  include/lwrcl.hpp
  include/cyclonedds_header.hpp
  include/publisher.hpp
  include/subscription.hpp
  DESTINATION include)

install(DIRECTORY ../../common/include/ DESTINATION include)

install(FILES
  cyclonedds-lwrcl.xml
  DESTINATION etc)
