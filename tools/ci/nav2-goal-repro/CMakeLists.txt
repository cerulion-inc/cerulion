cmake_minimum_required(VERSION 3.16)
project(nav2_goal_repro)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(repro_bin repro.cpp)
ament_target_dependencies(repro_bin rclcpp rclcpp_action example_interfaces std_msgs)
