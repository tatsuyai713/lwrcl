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

target_link_libraries(${PROJECT_NAME} PUBLIC nddsmetp nddscpp2 nddsc nddscore dl m pthread rt)

install(TARGETS ${PROJECT_NAME}
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin)

install(FILES
  include/lwrcl.hpp
  include/rtidds_header.hpp
  include/rtidds_qos.hpp
  include/publisher.hpp
  include/subscription.hpp
  DESTINATION include)

lwrcl_configure_runtime(${PROJECT_NAME})
