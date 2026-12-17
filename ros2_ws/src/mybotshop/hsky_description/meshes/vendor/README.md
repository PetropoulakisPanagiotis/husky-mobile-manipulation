# Vendored model assets

This directory contains only the third-party mesh assets used directly by the
HSKY robot description. Keeping them here makes `hsky_description` independent
of unrelated upstream description packages at runtime.

## `clearpath_a200/`

The body, upper chassis, wheel and bumper STL meshes were exported from the
corresponding A200 DAE files in `clearpath_platform_description` 1.3.4.
The shared robot description supplies the original diffuse colors.
The chassis collision STL is the convex hull of the side panels, underbody and
upper chassis from those meshes. The URDF models the axles and tubular bumpers
separately so the spaces between the chassis, tires and bumpers stay open.
[Clearpath license](clearpath_a200/LICENSE)

The project team designed the [basket mount collision mesh](../a200/a200_basket_mount_collision.stl)
and [Hokuyo pedestal](../accessories/sensors/hokuyo_ped.stl). Both live outside
the vendor directory.

## `xarm6/`

The seven arm visuals and the end-tool collision mesh come from the
`xarm_description` package in UFACTORY's `xarm_ros2` repository.
The same package supplies the [link inertias](../../urdf/config/xarm6/inertial/xarm6_type6_HT_BR2.yaml).
All eight STL files, the inertia YAML and the [UFACTORY license](xarm6/LICENSE)
match Git blobs in [xarm_ros2 at 34f6b766](https://github.com/xArm-Developer/xarm_ros2/tree/34f6b7667a47d8b2b934411701e85e76b6dab239).
This is a comparison revision. The repository has BSD-3-Clause terms and the
[package manifest](https://github.com/xArm-Developer/xarm_ros2/blob/34f6b7667a47d8b2b934411701e85e76b6dab239/xarm_description/package.xml)
still has a placeholder license field.

## `robotiq_2f_140/`

- Source package: `robotiq_description` 0.0.1 from the ROS 2
  `ros2_robotiq_gripper` repository
- Contents: visual and collision STL meshes for the Robotiq 2F-140 gripper
- All 12 STL files and the [BSD-3-Clause license](robotiq_2f_140/LICENSE)
  match Git blobs in [ros2_robotiq_gripper at a29c69b7](https://github.com/PickNikRobotics/ros2_robotiq_gripper/tree/a29c69b7516b7a97737b5e43e118e6598ace0832).

## `realsense_d455/`

- [Original D455 mesh](https://github.com/realsenseai/realsense-ros/blob/8a86cb88a428bdefa204759c899b84adc81606ae/realsense2_description/meshes/d455.stl) from `realsense2_description` 4.55.1.
- The local D455 STL has a different binary header and facet normals. All 51,162
  triangles retain the vertex coordinates and ordering from version 4.55.1.
  The binary header is blank. The modification record currently resides here
  and in the project notices. Review the [Apache-2.0 change notice requirement](https://www.apache.org/licenses/LICENSE-2.0) before redistributing this modified file.
- License and notices: retained in `realsense_d455/LICENSE`,
  `realsense_d455/NOTICE.md`, and `realsense_d455/Intel Copyright`

Do not remove or rename a vendored asset without updating the corresponding
`package://hsky_description/meshes/vendor/...` URI in `urdf/model/`.
