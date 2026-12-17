cmake_minimum_required(VERSION 3.8)
project(hsky_common)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(launch_inputs test/test_launch_inputs.py)
  ament_add_pytest_test(freeze_manipulator test/test_freeze_manipulator.py)
  ament_add_pytest_test(node_shutdown test/test_node_shutdown.py)
endif()

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
