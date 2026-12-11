cmake_minimum_required(VERSION 3.16.3)
project(lwrcl)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Include/link directories are inherited from the parent CMakeLists.txt
add_library(${PROJECT_NAME} SHARED
  src/${PROJECT_NAME}.cpp
  ../../common/src/common_runtime.cpp
)
target_include_directories(${PROJECT_NAME} BEFORE PUBLIC
  include
  ../../common/include
)

# Adaptive AUTOSAR DDS headers require this compile definition
target_compile_definitions(${PROJECT_NAME} PUBLIC ARA_COM_USE_CYCLONEDDS=1)

# Link against Adaptive AUTOSAR libraries + yaml-cpp
# CycloneDDS (ddsc/ddscxx) is a transitive dependency via ara_com — not linked directly.
target_link_libraries(${PROJECT_NAME} PUBLIC
  AdaptiveAutosarAP::ara_core
  AdaptiveAutosarAP::ara_com
  yaml-cpp
)
# rosgraph_msgs/Clock for simulation time (use_sim_time).
target_link_libraries(${PROJECT_NAME} PRIVATE rosgraph_msgs builtin_interfaces)

# Install targets
install(TARGETS ${PROJECT_NAME}
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin)

# Install headers
install(FILES
  include/lwrcl.hpp
  include/adaptive_autosar_header.hpp
  include/publisher.hpp
  include/subscription.hpp
  DESTINATION include)

install(DIRECTORY ../../common/include/ DESTINATION include)
