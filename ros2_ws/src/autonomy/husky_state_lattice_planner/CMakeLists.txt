cmake_minimum_required(VERSION 3.16)
project(husky_state_lattice_planner)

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

add_executable(husky_state_lattice_planner_node src/lattice_planner_node.cpp)
target_compile_features(husky_state_lattice_planner_node PUBLIC cxx_std_17)
target_include_directories(husky_state_lattice_planner_node PRIVATE include)
ament_target_dependencies(husky_state_lattice_planner_node
  geometry_msgs mrpt_msgs mrpt_nav_interfaces nav_msgs rclcpp tf2 tf2_ros)
install(TARGETS husky_state_lattice_planner_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_lattice_core test/test_lattice_core.cpp)
  target_compile_features(test_lattice_core PUBLIC cxx_std_17)
  target_include_directories(test_lattice_core PRIVATE include)
  add_test(NAME lattice_core COMMAND test_lattice_core)
endif()
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
