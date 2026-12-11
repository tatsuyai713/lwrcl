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
