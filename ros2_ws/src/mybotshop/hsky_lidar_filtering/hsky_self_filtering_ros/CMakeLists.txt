cmake_minimum_required(VERSION 3.22)
project(hsky_self_filtering_ros)

# Runtime point-cloud and navigation work should not default to an unoptimized build.
# An explicitly selected Debug/RelWithDebInfo configuration is still respected.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hsky_self_filtering_core REQUIRED)
find_package(laser_geometry REQUIRED)
find_package(OpenMP QUIET)
find_package(PCL REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_definitions(${PCL_DEFINITIONS})

function(enable_self_filter_openmp target_name)
  if(OpenMP_CXX_FOUND)
    target_link_libraries(${target_name} OpenMP::OpenMP_CXX)
    target_compile_definitions(
      ${target_name} PRIVATE ROBOT_SELF_FILTER_USE_OPENMP=1
    )
  endif()
endfunction()

add_library(${PROJECT_NAME} SHARED
  src/common/config/config_manager.cpp
  src/common/health/health_tracker.cpp
  src/common/health/timestamp_guard.cpp
  src/common/marker/model_markers.cpp
  src/frontends/laserscan/laserscan_frontend.cpp
  src/frontends/laserscan/laserscan_frame_adapter.cpp
  src/frontends/pointcloud/pointcloud_frontend.cpp
  src/frontends/pointcloud/pointcloud_frame_adapter.cpp
  src/node/self_filter_node_host.cpp
)

target_include_directories(${PROJECT_NAME}
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${EIGEN3_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME}
  ${PCL_LIBRARIES}
  hsky_self_filtering_core::pipeline
)

ament_target_dependencies(${PROJECT_NAME}
  geometry_msgs
  diagnostic_msgs
  diagnostic_updater
  hsky_self_filtering_core
  laser_geometry
  pcl_conversions
  rclcpp
  rcl_interfaces
  sensor_msgs
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
  visualization_msgs
)
enable_self_filter_openmp(${PROJECT_NAME})

add_executable(pointcloud_self_filter_node src/main/pointcloud_self_filter_main.cpp)
add_executable(laserscan_self_filter_node src/main/laserscan_self_filter_main.cpp)
foreach(frontend_target IN ITEMS pointcloud_self_filter_node laserscan_self_filter_node)
  target_include_directories(${frontend_target} PRIVATE src ${PCL_INCLUDE_DIRS})
  target_link_libraries(${frontend_target} ${PROJECT_NAME})
  ament_target_dependencies(${frontend_target} rclcpp)
  enable_self_filter_openmp(${frontend_target})
endforeach()


if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(test_config_manager
    test/test_config_manager.cpp
  )
  target_include_directories(test_config_manager PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
  )
  target_link_libraries(test_config_manager ${PROJECT_NAME})
  ament_target_dependencies(test_config_manager rclcpp)
  enable_self_filter_openmp(test_config_manager)

  ament_add_gtest(test_pointcloud_frame_adapter
    test/test_pointcloud_frame_adapter.cpp
  )
  target_include_directories(test_pointcloud_frame_adapter PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${EIGEN3_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
  )
  target_link_libraries(test_pointcloud_frame_adapter
    ${PROJECT_NAME}
    ${PCL_LIBRARIES}
  )
  ament_target_dependencies(test_pointcloud_frame_adapter
    pcl_conversions
    rclcpp
    sensor_msgs
    tf2_ros
  )
  enable_self_filter_openmp(test_pointcloud_frame_adapter)

  ament_add_gtest(test_laserscan_frame_adapter
    test/test_laserscan_frame_adapter.cpp
  )
  target_include_directories(test_laserscan_frame_adapter PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${EIGEN3_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
  )
  target_link_libraries(test_laserscan_frame_adapter
    ${PROJECT_NAME}
    ${PCL_LIBRARIES}
  )
  ament_target_dependencies(test_laserscan_frame_adapter
    laser_geometry
    pcl_conversions
    rclcpp
    sensor_msgs
    tf2
    tf2_ros
  )
  enable_self_filter_openmp(test_laserscan_frame_adapter)


  ament_add_gtest(test_health
    test/test_health.cpp
  )
  target_include_directories(test_health PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
  )
  target_link_libraries(test_health ${PROJECT_NAME})
  ament_target_dependencies(test_health
    diagnostic_msgs
    diagnostic_updater
    rclcpp
    std_msgs
  )

  ament_add_gtest(test_node_contract
    test/test_node_contract.cpp
  )
  target_include_directories(test_node_contract PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${EIGEN3_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
  )
  target_link_libraries(test_node_contract
    ${PROJECT_NAME}
    ${PCL_LIBRARIES}
  )
  ament_target_dependencies(test_node_contract
    diagnostic_msgs
    diagnostic_updater
    laser_geometry
    pcl_conversions
    rclcpp
    sensor_msgs
    tf2
    tf2_ros
    visualization_msgs
  )
  enable_self_filter_openmp(test_node_contract)

  ament_add_gtest(test_model_markers
    test/test_model_markers.cpp
  )
  target_include_directories(test_model_markers PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
  )
  target_link_libraries(test_model_markers ${PROJECT_NAME})
  ament_target_dependencies(test_model_markers
    hsky_self_filtering_core
    visualization_msgs
  )

  ament_add_pytest_test(test_launch_contract
    test/test_launch_contract.py
    TIMEOUT 30
  )
  ament_add_pytest_test(test_native_parameter_files
    test/test_native_parameter_files.py
    TIMEOUT 45
  )
  ament_add_pytest_test(test_topic_rate_monitor
    test/test_topic_rate_monitor.py
    TIMEOUT 45
    ENV "TOPIC_RATE_MONITOR_EXECUTABLE=${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/topic_rate_monitor.py"
  )
endif()

install(
  DIRECTORY config launch docs
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

install(
  FILES README.md ../LICENSE ../NOTICE
  DESTINATION share/${PROJECT_NAME}
)

install(
  TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS pointcloud_self_filter_node laserscan_self_filter_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME})
ament_package()

install(PROGRAMS scripts/topic_rate_monitor.py DESTINATION lib/${PROJECT_NAME})
