cmake_minimum_required(VERSION 3.8)
project(hsky_mujoco)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})

if("$ENV{HSKY_ENABLE_MUJOCO}" STREQUAL "1")
  find_package(ament_index_cpp REQUIRED)
  find_package(assimp REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(hsky_sim_interfaces REQUIRED)
  find_package(tinyxml2_vendor REQUIRED)
  find_package(TinyXML2 REQUIRED)
  find_package(mujoco_vendor REQUIRED)
  find_package(mujoco_ros2_control_plugins REQUIRED)
  find_package(OpenGL REQUIRED COMPONENTS OpenGL EGL)
  find_package(Threads REQUIRED)
  find_package(pluginlib REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(realtime_tools REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(std_srvs REQUIRED)

  add_executable(generate_scene src/generate_scene.cpp)
  target_compile_features(generate_scene PRIVATE cxx_std_17)
  target_link_libraries(generate_scene PRIVATE
    ament_index_cpp::ament_index_cpp
    assimp::assimp
    tinyxml2::tinyxml2
    mujoco::mujoco
  )
  install(TARGETS generate_scene DESTINATION lib/${PROJECT_NAME})

  add_library(hsky_gpu_lidar SHARED src/gpu_lidar.cpp)
  target_compile_features(hsky_gpu_lidar PRIVATE cxx_std_17)
  target_link_libraries(hsky_gpu_lidar PRIVATE mujoco::mujoco OpenGL::OpenGL OpenGL::EGL Threads::Threads)
  install(TARGETS hsky_gpu_lidar LIBRARY DESTINATION lib/${PROJECT_NAME}/mujoco_plugin)
  ament_index_register_resource(mujoco_plugins CONTENT "lib/${PROJECT_NAME}/mujoco_plugin")

  add_library(hsky_mujoco_gpu_lidar_publisher SHARED src/gpu_lidar_publisher.cpp)
  target_compile_features(hsky_mujoco_gpu_lidar_publisher PRIVATE cxx_std_17)
  ament_target_dependencies(hsky_mujoco_gpu_lidar_publisher sensor_msgs realtime_tools)
  target_link_libraries(hsky_mujoco_gpu_lidar_publisher
    mujoco::mujoco mujoco_ros2_control_plugins::mujoco_ros2_control_plugins
    pluginlib::pluginlib rclcpp::rclcpp)
  pluginlib_export_plugin_description_file(mujoco_ros2_control_plugins gpu_lidar_publisher.xml)
  install(TARGETS hsky_mujoco_gpu_lidar_publisher LIBRARY DESTINATION lib)

  add_library(hsky_mujoco_pick_scene SHARED src/pick_scene_observer.cpp)
  target_compile_features(hsky_mujoco_pick_scene PRIVATE cxx_std_17)
  ament_target_dependencies(hsky_mujoco_pick_scene geometry_msgs hsky_sim_interfaces std_srvs)
  target_link_libraries(hsky_mujoco_pick_scene
    mujoco::mujoco
    mujoco_ros2_control_plugins::mujoco_ros2_control_plugins
    pluginlib::pluginlib
    rclcpp::rclcpp
  )
  pluginlib_export_plugin_description_file(mujoco_ros2_control_plugins pick_scene_plugin.xml)
  install(TARGETS hsky_mujoco_pick_scene LIBRARY DESTINATION lib)
endif()

install(DIRECTORY config launch rviz sensors worlds DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE)
install(FILES LICENSE README.md INSTALL.md DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/drive_panel.py DESTINATION lib/${PROJECT_NAME} RENAME drive_panel)

install(PROGRAMS scripts/gt_odom_to_tf.py DESTINATION lib/${PROJECT_NAME} RENAME gt_odom_to_tf)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(world_launch test/test_world_launch.py)
  ament_add_pytest_test(drive_panel test/test_drive_panel.py)
  ament_add_pytest_test(odom_math test/test_odom_math.py)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_pytest_test(odom_adapter test/test_odom_adapter.py TIMEOUT 40)
  if("$ENV{HSKY_ENABLE_MUJOCO}" STREQUAL "1")
    find_package(ament_cmake_gtest REQUIRED)
    # Use the same native MuJoCo library as the production scene generator.
    add_executable(mujoco_model_probe test/model_probe.cpp)
    target_compile_features(mujoco_model_probe PRIVATE cxx_std_17)
    target_link_libraries(mujoco_model_probe PRIVATE mujoco::mujoco)
    add_dependencies(mujoco_model_probe generate_scene)
    ament_add_pytest_test(mass_com test/test_mass_com.py TIMEOUT 600
      ENV "HSKY_MUJOCO_MODEL_PROBE=${CMAKE_CURRENT_BINARY_DIR}/mujoco_model_probe" "PYTEST_ADDOPTS=-s")
    ament_add_gtest(terrain_friction test/test_terrain_friction.cpp)
    target_compile_features(terrain_friction PRIVATE cxx_std_17)
    target_compile_definitions(terrain_friction PRIVATE
      HSKY_MUJOCO_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
    target_link_libraries(terrain_friction mujoco::mujoco tinyxml2::tinyxml2)
    ament_add_gtest(lidar_range_noise test/test_lidar_range_noise.cpp)
    target_compile_features(lidar_range_noise PRIVATE cxx_std_17)
    ament_add_gtest(gpu_lidar_geometry test/test_gpu_lidar.cpp)
    target_compile_features(gpu_lidar_geometry PRIVATE cxx_std_17)
    target_compile_definitions(gpu_lidar_geometry PRIVATE
      HSKY_GPU_LIDAR_LIBRARY="$<TARGET_FILE:hsky_gpu_lidar>")
    target_link_libraries(gpu_lidar_geometry mujoco::mujoco)
    add_dependencies(gpu_lidar_geometry hsky_gpu_lidar)
    # GPU/CPU wall and schema cases, café, wheel mode and custom spawn/reset.
    ament_add_ros_isolated_pytest_test(lidar_pipeline test/test_lidar_pipeline.py TIMEOUT 600
      ENV "HSKY_ENABLE_MUJOCO=1" "ROS_LOCALHOST_ONLY=1")
  endif()
endif()

ament_package()
