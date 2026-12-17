cmake_minimum_required(VERSION 3.16)
project(hsky_robot_envelope)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/static_robot_envelope.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(static_envelope test/test_static_envelope.py)
endif()

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
