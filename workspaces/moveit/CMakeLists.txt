cmake_minimum_required(VERSION 3.22)
project(mrp_moveit_probe LANGUAGES CXX)
find_package(ament_cmake REQUIRED)
find_package(moveit_core REQUIRED)
find_package(pluginlib REQUIRED)

add_executable(check_planner check_planner.cpp)
set_target_properties(check_planner PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED YES CXX_EXTENSIONS NO)
ament_target_dependencies(check_planner moveit_core pluginlib)
