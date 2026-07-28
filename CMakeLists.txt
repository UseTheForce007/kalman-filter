cmake_minimum_required(VERSION 3.14)
project(kalman-filter VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Eigen3 REQUIRED)

add_library(kalman_parser
    src/parser.cpp
    src/ekf.cpp
)

target_include_directories(kalman_parser PUBLIC include)
target_link_libraries(kalman_parser PUBLIC Eigen3::Eigen)

option(BUILD_EXAMPLES "Build example programs" OFF)

if(BUILD_EXAMPLES)
    add_executable(kalman_example src/main.cpp)
    target_link_libraries(kalman_example PRIVATE kalman_parser)
endif()