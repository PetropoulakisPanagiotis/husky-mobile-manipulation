cmake_minimum_required(VERSION 3.8)
project(navigation_demo)

# Runtime point-cloud and navigation work should not default to an unoptimized build.
# An explicitly selected Debug/RelWithDebInfo configuration is still respected.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(mrpt_msgs REQUIRED)
find_package(mrpt_nav_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GlobalPlan.msg"
  "msg/ControllerCompletion.msg"
  DEPENDENCIES nav_msgs
)

# RViz panel used to call the controller start/stop Trigger services.
find_package(pluginlib REQUIRED)
find_package(rviz_common REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
set(CMAKE_AUTOMOC ON)

add_executable(mola_pointcloud_to_grid
  src/mola_pointcloud_to_grid.cpp
)
ament_target_dependencies(mola_pointcloud_to_grid
  rclcpp
  sensor_msgs
  nav_msgs
)
target_compile_features(mola_pointcloud_to_grid PUBLIC cxx_std_17)
target_compile_options(mola_pointcloud_to_grid PRIVATE -Wall -Wextra -Wpedantic)

add_executable(conservative_occupancy_grid
  src/conservative_occupancy_grid.cpp
)
ament_target_dependencies(conservative_occupancy_grid
  rclcpp
  rcl_interfaces
  nav_msgs
)
target_compile_features(conservative_occupancy_grid PUBLIC cxx_std_17)
target_compile_options(conservative_occupancy_grid PRIVATE -Wall -Wextra -Wpedantic)

add_executable(global_plan_manager
  src/global_plan_manager.cpp
)
target_include_directories(global_plan_manager PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
ament_target_dependencies(global_plan_manager
  rclcpp
  geometry_msgs
  sensor_msgs
  nav_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  mrpt_msgs
  mrpt_nav_interfaces
)
target_compile_features(global_plan_manager PUBLIC cxx_std_17)
target_compile_options(global_plan_manager PRIVATE -Wall -Wextra -Wpedantic)
rosidl_get_typesupport_target(navigation_demo_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(global_plan_manager "${navigation_demo_typesupport_target}")

add_library(adaptive_pure_pursuit_rviz_panel SHARED
  src/adaptive_pure_pursuit_panel.cpp
  include/navigation_demo/adaptive_pure_pursuit_panel.hpp
)
target_include_directories(adaptive_pure_pursuit_rviz_panel PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(adaptive_pure_pursuit_rviz_panel
  rclcpp
  rviz_common
  pluginlib
  std_msgs
  std_srvs
)
# The panel consumes the existing navigation_demo/ControllerCompletion message.
target_link_libraries(adaptive_pure_pursuit_rviz_panel
  Qt5::Widgets
  "${navigation_demo_typesupport_target}"
)
target_compile_features(adaptive_pure_pursuit_rviz_panel PUBLIC cxx_std_17)
target_compile_options(adaptive_pure_pursuit_rviz_panel PRIVATE -Wall -Wextra -Wpedantic)

pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)

install(
  TARGETS
    mola_pointcloud_to_grid
    conservative_occupancy_grid
    global_plan_manager
  DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS adaptive_pure_pursuit_rviz_panel
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  PROGRAMS
    scripts/adaptive_pure_pursuit.py
    scripts/nonlinear_pose_tracker.py
    scripts/robot_trajectory.py
    scripts/safety_release_limiter.py
    scripts/mola_gt_evaluator.py
  DESTINATION lib/${PROJECT_NAME}
)

# Keep the launch helper alongside the navigation_demo.msg module installed by rosidl.
ament_get_python_install_dir(PYTHON_INSTALL_DIR)
install(FILES navigation_demo/launch_inputs.py DESTINATION ${PYTHON_INSTALL_DIR}/${PROJECT_NAME})

# Python executables import these helpers from the same
# installed lib/navigation_demo directory.
install(
  FILES
    scripts/adaptive_pure_pursuit_core.py
    scripts/nonlinear_pose_tracker_core.py
    scripts/adaptive_pure_pursuit_geometry.py
    scripts/adaptive_pure_pursuit_collision.py
    scripts/safety_release_limiter_core.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

ament_export_include_directories(include)
ament_export_dependencies(geometry_msgs rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(navigation_planner_backend_selection
    test/test_planner_backend_selection_without_ros.py
    TIMEOUT 40
  )
  ament_add_pytest_test(nonlinear_pose_tracker_without_ros
    test/test_nonlinear_pose_tracker_without_ros.py
    TIMEOUT 40
  )
  ament_add_pytest_test(navigation_controller_operation
    test/test_controller_operation.py
    TIMEOUT 55
  )
  ament_add_pytest_test(navigation_safety_release_gate
    test/test_safety_release_gate.py
    TIMEOUT 30
  )
  ament_add_pytest_test(adaptive_pure_pursuit_core_circle_sim
    test/test_adaptive_pure_pursuit_core_circle_sim.py
    TIMEOUT 40
  )
  ament_add_pytest_test(navigation_controller_interface_without_ros
    test/test_navigation_controller_interface_without_ros.py
    TIMEOUT 40
  )
  ament_add_pytest_test(path_yaw_diagnostics
    test/test_path_yaw_diagnostics.py
    TIMEOUT 40
  )
  ament_add_pytest_test(rotation_sweep_collision
    test/test_rotation_sweep_collision.py
    TIMEOUT 40
  )
  ament_add_pytest_test(yaw_diagnostic_publishing_without_ros
    test/test_yaw_diagnostic_publishing_without_ros.py
    TIMEOUT 40
  )
endif()

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
