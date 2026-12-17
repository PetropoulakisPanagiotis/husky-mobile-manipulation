cmake_minimum_required(VERSION 3.22)
project(hsky_obstacle_filtering)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
find_package(hsky_lidar_fusion REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)

# Reusable algorithms have no ROS, SelfFilter, Fusion or robot-model dependency.
add_library(${PROJECT_NAME}_pipeline SHARED src/obstacle_filter_pipeline.cpp)
set_target_properties(${PROJECT_NAME}_pipeline PROPERTIES EXPORT_NAME pipeline)
target_include_directories(${PROJECT_NAME}_pipeline PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME}_pipeline PUBLIC ${PCL_LIBRARIES})

# The current message-specific entry is PointCloud2; the package owns the
# obstacle-filtering responsibility rather than a sensor or message format.
add_executable(pointcloud_obstacle_filter_node src/pointcloud_obstacle_filter_node.cpp)
target_link_libraries(pointcloud_obstacle_filter_node ${PROJECT_NAME}_pipeline)
ament_target_dependencies(pointcloud_obstacle_filter_node
  hsky_lidar_fusion pcl_conversions rclcpp rcl_interfaces sensor_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  foreach(test_name IN ITEMS test_roi_height_filter test_centroid_voxel_downsampler)
    ament_add_gtest(${test_name} test/algorithms/${test_name}.cpp)
    target_link_libraries(${test_name} ${PROJECT_NAME}_pipeline)
  endforeach()
  ament_add_gtest(test_obstacle_filter_pipeline test/pipeline/test_obstacle_filter_pipeline.cpp)
  target_link_libraries(test_obstacle_filter_pipeline ${PROJECT_NAME}_pipeline)
  ament_add_pytest_test(test_pointcloud_obstacle_filter
    test/ros/test_pointcloud_obstacle_filter.py TIMEOUT 60)
  ament_add_pytest_test(test_launch_contract test/test_launch_contract.py TIMEOUT 30)
endif()

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)
install(FILES README.md LICENSE NOTICE DESTINATION share/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}_pipeline EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib)
install(TARGETS pointcloud_obstacle_filter_node DESTINATION lib/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(PCL)
ament_package()
