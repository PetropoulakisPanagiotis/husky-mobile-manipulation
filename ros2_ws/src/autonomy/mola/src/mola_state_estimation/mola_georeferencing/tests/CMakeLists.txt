# C++ unit tests:
mola_add_test(
  TARGET  test_imu_attitude
  SOURCES test_imu_attitude.cpp
  LINK_LIBRARIES
    mola::mola_georeferencing
)

mola_add_test(
  TARGET  test_imu_full_attitude
  SOURCES test_imu_full_attitude.cpp
  LINK_LIBRARIES
    mola::mola_georeferencing
)

mola_add_test(
  TARGET  test_gnss_degeneracy
  SOURCES test_gnss_degeneracy.cpp
  LINK_LIBRARIES
    mola::mola_georeferencing
)

mola_add_test(
  TARGET  test_gnss_sensor_pose_offset
  SOURCES test_gnss_sensor_pose_offset.cpp
  LINK_LIBRARIES
    mola::mola_georeferencing
)

mola_add_test(
  TARGET  test_recenter_georeference
  SOURCES test_recenter_georeference.cpp
  LINK_LIBRARIES
    mola::mola_georeferencing
)
