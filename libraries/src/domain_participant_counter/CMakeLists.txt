cmake_minimum_required(VERSION 3.16.3)
project(domain_participant_counter LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)
if(NOT fastcdr_FOUND)
    find_package(fastcdr REQUIRED)
endif()
if(NOT foonathan_memory_FOUND)
    find_package(foonathan_memory REQUIRED)
endif()
if(NOT fastdds_FOUND)
    find_package(fastdds REQUIRED)
endif()
if(NOT tinyxml2_FOUND)
    find_package(tinyxml2 REQUIRED)
endif()

add_executable(${PROJECT_NAME} src/${PROJECT_NAME}.cpp)
target_link_libraries(${PROJECT_NAME} PRIVATE fastdds fastcdr Threads::Threads)

# Cross-compiled tool binaries are not used by target runtime packages and can
# trigger CMake relink install errors on QNX toolchains.
if(NOT CMAKE_CROSSCOMPILING)
    install(TARGETS ${PROJECT_NAME}
            LIBRARY DESTINATION lib
            RUNTIME DESTINATION bin)
endif()
