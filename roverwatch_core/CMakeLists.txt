# roverwatch_core: the supervisor's safety logic as a plain C++17 library.
# No ROS: builds and tests standalone with CMake, and colcon builds it as a
# plain CMake package so roverwatch_ros can find_package() it.
cmake_minimum_required(VERSION 3.16)
project(roverwatch_core VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(roverwatch_core src/supervisor.cpp)
target_include_directories(roverwatch_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_options(roverwatch_core PRIVATE -Wall -Wextra -Wpedantic -Werror)
set_target_properties(roverwatch_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Installed with a CMake package config, for roverwatch_ros.
install(TARGETS roverwatch_core EXPORT roverwatch_coreTargets ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(EXPORT roverwatch_coreTargets NAMESPACE roverwatch::
  FILE roverwatch_coreConfig.cmake DESTINATION lib/cmake/roverwatch_core)

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  add_executable(test_supervisor test/test_supervisor.cpp)
  target_link_libraries(test_supervisor roverwatch_core GTest::gtest_main)
  target_compile_options(test_supervisor PRIVATE -Wall -Wextra -Werror)
  include(GoogleTest)
  gtest_discover_tests(test_supervisor)
endif()
