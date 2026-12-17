cmake_minimum_required(VERSION 3.8)
project(simple_astar_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mrpt_msgs REQUIRED)
find_package(mrpt_nav_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(simple_astar_planner_node
  src/simple_astar_planner_node.cpp
)

target_compile_features(simple_astar_planner_node PUBLIC cxx_std_17)

ament_target_dependencies(simple_astar_planner_node
  geometry_msgs
  mrpt_msgs
  mrpt_nav_interfaces
  nav_msgs
  rclcpp
  tf2
  tf2_ros
)

install(TARGETS
  simple_astar_planner_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
