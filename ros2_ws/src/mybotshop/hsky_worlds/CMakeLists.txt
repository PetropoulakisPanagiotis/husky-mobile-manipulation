cmake_minimum_required(VERSION 3.8)
project(hsky_worlds)
find_package(ament_cmake REQUIRED)

install(DIRECTORY gazebo mujoco assets config DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(paired_worlds test/test_paired_worlds.py)
endif()
ament_package()
