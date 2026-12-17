cmake_minimum_required(VERSION 3.8)
project(hsky_description)

find_package(ament_cmake REQUIRED)

install(
  PROGRAMS
    scripts/frozen_manipulator_joint_state.py
    scripts/compute_center_of_mass.py
    scripts/center_of_mass_viz.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY docs launch urdf rviz meshes config
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(center_of_mass test/test_center_of_mass.py)
  ament_add_pytest_test(accessory_model test/test_accessory_model.py)
  ament_add_pytest_test(wheel_geometry test/test_wheel_geometry.py)
  ament_add_pytest_test(simulation_backends test/test_simulation_backends.py)
endif()

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})
ament_package()
