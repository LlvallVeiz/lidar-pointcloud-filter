cmake_minimum_required(VERSION 3.16)
project(lidar_pointcloud_filter CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(lpf_core
  src/io.cpp src/scene.cpp src/filters.cpp
  src/ransac.cpp src/clustering.cpp src/pipeline.cpp)
target_include_directories(lpf_core PUBLIC src)
target_compile_options(lpf_core PRIVATE -Wall -Wextra)

add_executable(lidar_filter src/main.cpp)
target_link_libraries(lidar_filter PRIVATE lpf_core)

enable_testing()
add_executable(run_tests tests/test_main.cpp)
target_link_libraries(run_tests PRIVATE lpf_core)
add_test(NAME unit_tests COMMAND run_tests)
