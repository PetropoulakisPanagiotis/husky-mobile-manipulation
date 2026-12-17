# Third-Party Notices

This research workspace for the Husky mobile manipulator at the Technical University of Munich (TUM) builds on software, robot models and assets developed by external organizations and open-source contributors. We gratefully acknowledge their work.

This is a living, non-exhaustive inventory of the principal components in the simulation workspace. The root [LICENSE](LICENSE) (MIT) applies to project contributions covered by it. Third-party and separately licensed components retain their own terms. The project citation in [README.md](README.md) does not replace upstream citations or attribution.

## Robot platform and manufacturer assets

| Component | Upstream source | License and local references |
| --- | --- | --- |
| Clearpath Robotics — Husky A200 | [Clearpath platform description 1.3.4](https://github.com/clearpathrobotics/clearpath_common/tree/92926ed74da9973ec69a467e82a5ba060668b4fe) | Chassis, wheels and bumpers. [BSD-3-Clause](ros2_ws/src/mybotshop/hsky_description/meshes/vendor/clearpath_a200/LICENSE) |
| UFACTORY — xArm6 | [xarm_ros2](https://github.com/xArm-Developer/xarm_ros2) | Arm models and inertial parameters. [Repository BSD-3-Clause license](ros2_ws/src/mybotshop/hsky_description/meshes/vendor/xarm6/LICENSE) |
| Robotiq 2F-140 meshes | [Robotiq](https://robotiq.com/), [PickNik ROS 2 gripper](https://github.com/PickNikRobotics/ros2_robotiq_gripper) | BSD-3-Clause; © 2022 PickNik Robotics. `robotiq_description` 0.0.1. [License](ros2_ws/src/mybotshop/hsky_description/meshes/vendor/robotiq_2f_140/LICENSE). |
| Intel RealSense D455 mesh | [realsense-ros](https://github.com/realsenseai/realsense-ros) | `realsense2_description` 4.55.1 with [modified STL header and normals](ros2_ws/src/mybotshop/hsky_description/meshes/vendor/README.md#realsense_d455); retained [Apache-2.0 license](ros2_ws/src/mybotshop/hsky_description/meshes/vendor/realsense_d455/LICENSE), [NOTICE](ros2_ws/src/mybotshop/hsky_description/meshes/vendor/realsense_d455/NOTICE.md), [Intel Copyright](ros2_ws/src/mybotshop/hsky_description/meshes/vendor/realsense_d455/Intel%20Copyright). |
| MuJoCo Café | [Model credits, sources and local adaptations](ros2_ws/src/mybotshop/hsky_mujoco/worlds/cafe_assets/ATTRIBUTION.md) | OpenRobotics Café (CC0 1.0), office desk and chair (CC BY 4.0). |

See also the [vendored mesh provenance](ros2_ws/src/mybotshop/hsky_description/meshes/vendor/README.md). Manufacturer names are used for identification and do not imply endorsement.

### Project mechanical designs

The project team designed the camera brackets, mounting fixtures and storage
assembly in `hsky_description/meshes/accessories/{3d_brackets,fixtures,storage}`.
The team also designed the [Hokuyo pedestal](ros2_ws/src/mybotshop/hsky_description/meshes/accessories/sensors/hokuyo_ped.stl)
and [A200 basket mount collision mesh](ros2_ws/src/mybotshop/hsky_description/meshes/a200/a200_basket_mount_collision.stl).
The front and rear Husky bumpers are Clearpath assets. Their provenance and
license are recorded in the [vendor inventory](ros2_ws/src/mybotshop/hsky_description/meshes/vendor/README.md#clearpath_a200).

### Independently generated sensor housing models

The OS0, Hokuyo UST-10LX and PhidgetSpatial Precision MOT0110 visuals are
independent parametric approximations. The generators use dimensions and
original design choices without importing manufacturer geometry or branding.

See the [sensor mesh provenance and regeneration guide](ros2_ws/src/mybotshop/hsky_description/meshes/accessories/sensors/README.md)
for dimensional references, units and limitations. These unofficial models are
project-generated assets, distinct from the remaining manufacturer-supplied
meshes and software. Any project license grant is subject to the applicable
rights of the contributors and their institutions. The names of the sensors
identify compatible hardware and do not imply manufacturer endorsement.

## Vendored and adapted software

| Component | Upstream source / attribution | License and local references |
| --- | --- | --- |
| Differential-drive controller | [ros2_controllers](https://github.com/ros-controls/ros2_controllers) | Apache-2.0 (2.54.1); [upstream license](ros2_ws/src/third_party/ros2_controllers_humble/diff_drive_controller/LICENSE), retained source headers and documented local changes. |
| Keyboard teleoperation | [teleop_twist_keyboard](https://github.com/ros-teleop/teleop_twist_keyboard) | [Local license](ros2_ws/src/third_party/teleop_twist_keyboard/LICENSE) contains three-clause BSD terms despite its heading. See also the [module copyright and terms](ros2_ws/src/third_party/teleop_twist_keyboard/NOTICE). |
| Husky LiDAR self-filtering | Chen Jun (TUM) adapted [robot_self_filter](https://github.com/leggedrobotics/robot_self_filter). Panagiotis Petropoulakis maintains the core and ROS packages. | BSD-3-Clause, © 2008 Willow Garage, Inc., © 2026 JunChen. The NOTICE also includes the upstream robot_self_filter contributors’ BSD terms for reference. [License](ros2_ws/src/mybotshop/hsky_lidar_filtering/LICENSE), [NOTICE](ros2_ws/src/mybotshop/hsky_lidar_filtering/NOTICE). |
| Husky post-fusion obstacle filtering | TUM project code by Chen Jun, maintained by Panagiotis Petropoulakis | BSD-3-Clause, © 2026 JunChen. [License](ros2_ws/src/mybotshop/hsky_lidar_filtering/hsky_obstacle_filtering/LICENSE), [NOTICE](ros2_ws/src/mybotshop/hsky_lidar_filtering/hsky_obstacle_filtering/NOTICE). |
| Husky LiDAR fusion | TUM project code maintained by Panagiotis Petropoulakis | BSD-3-Clause, © 2026 petropoulakis. [pointcloud2_xyz.hpp](ros2_ws/src/mybotshop/hsky_lidar_filtering/hsky_lidar_fusion/include/hsky_lidar_fusion/pointcloud2_xyz.hpp) credits the MyBotShop Team. [License](ros2_ws/src/mybotshop/hsky_lidar_filtering/hsky_lidar_fusion/LICENSE). |
| Husky manipulation integration | [MoveIt 2](https://moveit.picknik.ai/) and project code | Chen Jun developed the original tabletop and basket demo. Panagiotis Petropoulakis maintains [hsky_moveit_config](ros2_ws/src/mybotshop/hsky_moveit_config/package.xml) and [hsky_pick_place](ros2_ws/src/mybotshop/hsky_pick_place/README.md). Original project code is MIT. |
| Gazebo gripper joint states | Husky ROS 2 project contributors, [gripper_joint_states_for_tf.cpp](ros2_ws/src/mybotshop/hsky_gazebo/src/gripper_joint_states_for_tf.cpp) | [BSD-3-Clause](ros2_ws/src/mybotshop/hsky_gazebo/LICENSE.gripper_joint_states_for_tf) |
| MOLA SLAM | [MOLA](https://github.com/MOLAorg/mola), [documentation](https://docs.mola-slam.org/) | GPL-3.0-only and BSD-3-Clause, depending on component. [License overview](ros2_ws/src/autonomy/mola/src/mola/LICENSE), [vendored modules](ros2_ws/src/autonomy/mola/src/). |
| mp2p_icp | [mp2p_icp](https://github.com/MOLAorg/mp2p_icp) | BSD-3-Clause; © 2005–2019 individual contributors. [COPYING](ros2_ws/src/autonomy/mola/src/mp2p_icp/COPYING). |
| OctoMap mapping | [octomap_mapping](https://github.com/OctoMap/octomap_mapping); Armin Hornung | BSD-3-Clause source headers (2.3.1); [consolidated source notices](ros2_ws/src/autonomy/octomap_mapping-ros2/LICENSE). See [local voxel expiration extension](ros2_ws/src/autonomy/octomap_mapping-ros2/octomap_server/DECAY.md). |

Package manifest declarations do not establish licensing for every file or asset. Nested libraries and datasets retain their own licenses. For MOLA and other GPL-covered components, applicable copyleft and corresponding-source obligations must be respected when distributing software.

### MOLA modules and test datasets

The vendored MOLA source stack builds on the work of José Luis Blanco-Claraco
and the MOLA and mp2p_icp contributors. Keep all original component and nested
library licenses. The declared versions and immutable upstream comparison
references for the seven vendored repositories are listed in the [MOLA source provenance](documentation/third_party_sources.md#mola-source-stack).

| Additional MOLA module | Local license |
| --- | --- |
| [mola_common](https://github.com/MOLAorg/mola_common) | [BSD-3-Clause](ros2_ws/src/autonomy/mola/src/mola_common/LICENSE) |
| [mola_imu_preintegration](https://github.com/MOLAorg/mola_imu_preintegration) | [GPLv3](ros2_ws/src/autonomy/mola/src/mola_imu_preintegration/LICENSE) |
| [mola_lidar_odometry](https://github.com/MOLAorg/mola_lidar_odometry) | [GPLv3](ros2_ws/src/autonomy/mola/src/mola_lidar_odometry/LICENSE) |
| [mola_sm_loop_closure](https://github.com/MOLAorg/mola_sm_loop_closure) | [GPLv3](ros2_ws/src/autonomy/mola/src/mola_sm_loop_closure/LICENSE) |
| [mola_state_estimation](https://github.com/MOLAorg/mola_state_estimation) | [GPLv3 estimator components](ros2_ws/src/autonomy/mola/src/mola_state_estimation/LICENSE) and [BSD-3-Clause metapackage](ros2_ws/src/autonomy/mola/src/mola_state_estimation/mola_state_estimation/LICENSE) |

#### Package and source notices

Four MOLA packages declare BSD-3-Clause, but some source files carry GPLv3
headers. We retain both notices. See the [upstream summary and affected files](documentation/third_party_sources.md#package-and-file-license-discrepancies).

The ImGui visualization backend includes [Dear ImGui](ros2_ws/src/autonomy/mola/src/mola/mola_viz_imgui/3rdparty/imgui/LICENSE.txt)
and [ImPlot](ros2_ws/src/autonomy/mola/src/mola/mola_viz_imgui/3rdparty/implot/LICENSE)
under MIT. Retain the [ImPlot source credits](ros2_ws/src/autonomy/mola/src/mola/mola_viz_imgui/ImPlot-NOTICE.txt)
alongside its license. The [font notices](ros2_ws/src/autonomy/mola/src/mola/mola_viz_imgui/3rdparty/imgui/misc/fonts/NOTICE.md)
cover the bundled and embedded fonts under OFL 1.1, Apache-2.0 and MIT.

The [MOLA](ros2_ws/src/autonomy/mola/src/mola/docs/source/license.txt) and
[mp2p_icp](ros2_ws/src/autonomy/mola/src/mp2p_icp/docs/source/license.txt) documentation trees
include [Doxyrest](https://github.com/vovkos/doxyrest/blob/57430ce2fae4afb3a0fb715930ae4a13815dfd97/LICENSE.txt)
configuration and templates under MIT. The MOLA search template includes
[Sphinx and Read the Docs theme notices](ros2_ws/src/autonomy/mola/src/mola/docs/source/_templates/NOTICE.txt).

#### Optional test data

[MOLA test datasets 0.5.0](https://github.com/MOLAorg/mola_test_datasets/tree/3d1d930219b8b1187a8d19a4cd70b85258d34308) are an optional
external test dependency. See the [installation instructions](ros2_ws/src/autonomy/mola/mola_build.md#optional-test-datasets).
The [upstream manifest](https://github.com/MOLAorg/mola_test_datasets/blob/3d1d930219b8b1187a8d19a4cd70b85258d34308/package.xml)
declares BSD-3-Clause for the package and g2o, CC-BY-3.0 for Radish and UAL,
CC-BY-NC-SA-3.0 for KITTI and CC-BY-NC-SA-4.0 for MulRan.
The recordings and the [three odometry reference trajectories](https://github.com/MOLAorg/mola_lidar_odometry/tree/87fc986a58684c3546d108c9232d35d963f27fb1/test)
are separate, optional downloads. Check the terms for each before use or
redistribution. The recording package lists no separate license for the trajectories.

## External dependencies

The [MOLA build](ros2_ws/src/autonomy/mola/mola_build.md) installs
[MRPT 2.15.21](https://github.com/MRPT/mrpt_ros/tree/9acf68fb9944ccdce61358db32f9f45b618c872a)
and fetches [mrpt_ros_bridge 3.5.3](https://github.com/MRPT/mrpt_ros_bridge/blob/03e471b0be74aebfb6761c254e94e8c5fbfe00fe/COPYING)
separately. Preserve their license files when redistributing them.

We also acknowledge the wider robotics ecosystem: [ROS 2 Humble](https://docs.ros.org/en/humble/), [Gazebo Fortress](https://gazebosim.org/docs/fortress/), [ros2_control](https://control.ros.org/humble/), [MoveIt 2](https://moveit.picknik.ai/), [Nav2](https://docs.nav2.org/), [MRPT](https://www.mrpt.org/), [RealSense ROS](https://github.com/realsenseai/realsense-ros), [Hokuyo](https://www.hokuyo-aut.jp/) and [Phidgets](https://www.phidgets.com/). Installed dependencies are governed by the licenses of their respective versions.

See the [source inventory](documentation/third_party_sources.md) for controller and OctoMap changes, the MOLA comparison and upstream revisions. Preserve component licenses, notices, attribution and change records when updating these sources.
