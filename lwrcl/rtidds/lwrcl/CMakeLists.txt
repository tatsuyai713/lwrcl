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

target_link_libraries(${PROJECT_NAME} PUBLIC nddsmetp nddscpp2 nddsc nddscore yaml-cpp dl m pthread rt)
# rosgraph_msgs/Clock for simulation time (use_sim_time).
target_link_libraries(${PROJECT_NAME} PRIVATE rosgraph_msgs builtin_interfaces)

install(TARGETS ${PROJECT_NAME}
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin)

install(FILES
  include/lwrcl.hpp
  include/rtidds_header.hpp
  include/publisher.hpp
  include/subscription.hpp
  DESTINATION include)

install(DIRECTORY ../../common/include/ DESTINATION include)
