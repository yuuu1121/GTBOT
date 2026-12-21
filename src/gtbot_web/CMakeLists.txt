cmake_minimum_required(VERSION 3.8)
project(gtbot_web)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)  # the overview node walks a 12 MB cloud; never build it unoptimized
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(cloud_overview_node src/cloud_overview_node.cpp)
ament_target_dependencies(cloud_overview_node rclcpp sensor_msgs)

install(TARGETS cloud_overview_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/web_server.py scripts/record_case.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY web launch config DESTINATION share/${PROJECT_NAME})

ament_package()
