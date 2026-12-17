cmake_minimum_required(VERSION 3.8)
project(hsky_gazebo)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Core ROS 2 dependencies used by the remaining C++ nodes.
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hsky_sim_interfaces REQUIRED)
find_package(ros_gz_bridge REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(nav2_msgs REQUIRED)

# Package-local service interfaces.
find_package(rosidl_default_generators REQUIRED)

# Gazebo Fortress / Ignition dependencies used by the model helper nodes/plugin.
find_package(ignition-transport11 REQUIRED)
find_package(ignition-msgs8 REQUIRED)
find_package(ignition-math6 REQUIRED)
find_package(ignition-plugin1 REQUIRED)
find_package(ignition-gazebo6 REQUIRED)

# Image saver dependencies.
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/LinkCmd.srv"
  DEPENDENCIES geometry_msgs
)

# -----------------------------------------------------------------------------
# Robot/manipulator initialization helpers (controller-based; no MoveIt).
# -----------------------------------------------------------------------------
add_executable(manipulator_initial_pose src/manipulator_initial_pose.cpp)
ament_target_dependencies(manipulator_initial_pose
  rclcpp
  rclcpp_action
  control_msgs
  trajectory_msgs
)

add_executable(gripper_joint_states_for_tf src/gripper_joint_states_for_tf.cpp)
ament_target_dependencies(gripper_joint_states_for_tf rclcpp sensor_msgs urdf)

add_executable(gripper_init src/gripper_init.cpp)
ament_target_dependencies(gripper_init
  rclcpp
  rclcpp_action
  control_msgs
)

# -----------------------------------------------------------------------------
# Gazebo helpers.
# -----------------------------------------------------------------------------
add_executable(get_model_pose src/get_model_pose.cpp)
ament_target_dependencies(get_model_pose
  rclcpp
  geometry_msgs
  ignition-transport11
  ignition-msgs8
  ignition-math6
)

add_library(DynamicLinkPlugin SHARED src/link_plugin.cpp)
ament_target_dependencies(DynamicLinkPlugin
  ignition-gazebo6
  ignition-transport11
  ignition-msgs8
  ignition-plugin1
)

add_executable(attacher src/attacher.cpp)
ament_target_dependencies(attacher
  hsky_sim_interfaces
  ros_gz_bridge
  rclcpp
  geometry_msgs
  ignition-msgs8
  ignition-transport11
)
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp"
)

target_link_libraries(attacher "${cpp_typesupport_target}")
# -----------------------------------------------------------------------------
# Navigation / utility nodes.
# -----------------------------------------------------------------------------
add_executable(navigation_naive src/navigation_naive.cpp)
ament_target_dependencies(navigation_naive
  rclcpp
  rclcpp_action
  nav2_msgs
  geometry_msgs
)

add_executable(image_saver src/image_saver.cpp)
ament_target_dependencies(image_saver
  rclcpp
  sensor_msgs
  cv_bridge
)
target_include_directories(image_saver PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(image_saver ${OpenCV_LIBRARIES})

# -----------------------------------------------------------------------------
# Installation.
# -----------------------------------------------------------------------------
install(
  TARGETS
    manipulator_initial_pose
    gripper_init
    gripper_joint_states_for_tf
    get_model_pose
    attacher
    navigation_naive
    image_saver
  DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS DynamicLinkPlugin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib
)

install(
  DIRECTORY
    launch
    config
    worlds
    rviz
  DESTINATION share/${PROJECT_NAME}
  PATTERN "*.yaml.in" EXCLUDE
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

# One RGB-D mapping, expanded with the two sensor names expected by Gazebo.
foreach(camera IN ITEMS wrist_camera basket_camera)
  configure_file(config/sensors/rgbd_camera.yaml.in ${camera}.yaml @ONLY)
  install(FILES ${CMAKE_CURRENT_BINARY_DIR}/${camera}.yaml
    DESTINATION share/${PROJECT_NAME}/config/sensors)
endforeach()

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(control_startup test/test_control_startup.py)
  ament_add_pytest_test(sensor_switches test/test_sensor_switches.py)
  ament_add_pytest_test(grasp_entities test/test_grasp_entities.py TIMEOUT 50
    ENV "HSKY_TEST_PLUGIN_DIR=$<TARGET_FILE_DIR:DynamicLinkPlugin>")
  ament_add_pytest_test(gripper_joint_states_for_tf test/test_gripper_joint_states_for_tf.py TIMEOUT 25
    ENV "GRIPPER_STATES_EXECUTABLE=$<TARGET_FILE:gripper_joint_states_for_tf>" "ROS_LOCALHOST_ONLY=1")
  ament_add_pytest_test(gripper_init test/test_gripper_init.py TIMEOUT 55
    ENV "GRIPPER_INIT_EXECUTABLE=$<TARGET_FILE:gripper_init>" "ROS_LOCALHOST_ONLY=1")
endif()

ament_export_dependencies(rosidl_default_runtime)
install(FILES LICENSE LICENSE.gripper_joint_states_for_tf DESTINATION share/${PROJECT_NAME})
ament_package()
