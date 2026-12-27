cmake_minimum_required(VERSION 3.22)
project(mrp_smoke LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(reply reply.cpp)
set_target_properties(reply PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED YES CXX_EXTENSIONS NO)
ament_target_dependencies(reply rclcpp std_msgs)
install(TARGETS reply DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS check_exchange.py DESTINATION lib/${PROJECT_NAME} RENAME check_exchange)
ament_package()
