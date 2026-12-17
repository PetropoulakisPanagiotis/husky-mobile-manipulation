cmake_minimum_required(VERSION 3.8)
project(hsky_lidar_fusion)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
find_package(pcl_conversions REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_definitions(${PCL_DEFINITIONS})

add_executable(lidar_fusion_node src/lidar_fusion_node.cpp)
target_compile_features(lidar_fusion_node PUBLIC cxx_std_17)
target_include_directories(lidar_fusion_node PRIVATE include ${PCL_INCLUDE_DIRS})
target_link_directories(lidar_fusion_node PRIVATE ${PCL_LIBRARY_DIRS})
target_link_libraries(lidar_fusion_node ${PCL_LIBRARIES})
ament_target_dependencies(lidar_fusion_node
  geometry_msgs
  message_filters
  pcl_conversions
  rcl_interfaces
  rclcpp
  sensor_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

install(TARGETS lidar_fusion_node DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

install(FILES README.md LICENSE DESTINATION share/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  set(ament_cmake_flake8_CONFIG_FILE
    "${CMAKE_CURRENT_SOURCE_DIR}/ament_flake8.ini"
  )
  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_fusion_core test/test_fusion_core.cpp)
  target_include_directories(test_fusion_core PRIVATE include ${PCL_INCLUDE_DIRS})
  target_link_libraries(test_fusion_core ${PCL_LIBRARIES})
  ament_target_dependencies(test_fusion_core
    pcl_conversions
    rclcpp
    sensor_msgs
    tf2
  )
  ament_add_pytest_test(test_fusion_launch_contract
    test/test_fusion_launch_contract.py
    TIMEOUT 30
  )
  ament_add_pytest_test(test_fusion_parameter_contract
    test/test_fusion_parameter_contract.py
    ENV HSKY_FUSION_TEST_EXECUTABLE=$<TARGET_FILE:lidar_fusion_node>
    TIMEOUT 90
  )
endif()

ament_export_include_directories(include)
ament_package()
