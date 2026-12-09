cmake_minimum_required(VERSION 3.16)
project(roverwatch_ros)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(roverwatch_msgs REQUIRED)
find_package(roverwatch_core REQUIRED)  # plain CMake package, no ROS

add_executable(supervisor src/supervisor_node.cpp)
target_link_libraries(supervisor roverwatch::roverwatch_core)
target_compile_options(supervisor PRIVATE -Wall -Wextra -Werror)
ament_target_dependencies(supervisor rclcpp geometry_msgs nav_msgs sensor_msgs tf2_ros roverwatch_msgs)

install(TARGETS supervisor DESTINATION lib/${PROJECT_NAME})
ament_package()
