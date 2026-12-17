# Husky simulation guides

Start with the [installation guide](installation_scripts/README.md) for Ubuntu 22.04 and ROS 2 Humble.
Run commands from the root of `husky-mobile-manipulation`. Use the same
`--backend` value for dependency installation, building and [sourcing each terminal](installation_scripts/README.md#source-and-launch).
Choose `gazebo`, `mujoco` or `all`. A combined build supports either simulator. Launch one at a time.

## Run a simulation

| Task | Guide |
| --- | --- |
| Configure local ROS discovery | [Cyclone DDS profiles for Linux and WSL](network_resources/dds_files/README.md) · [Optional network and device checks](network_resources/README.md) |
| Start Gazebo Fortress | [Launch and sensor settings](../ros2_ws/src/mybotshop/hsky_gazebo/README.md) · [Camera conventions](simulation/gazebo_depth_cameras.md) |
| Start MuJoCo 4 | [Overlay setup](../ros2_ws/src/mybotshop/hsky_mujoco/INSTALL.md) · [Driving and visualization](../ros2_ws/src/mybotshop/hsky_mujoco/README.md) |
| Compare the same layout | [Shared world aliases and contact settings](../ros2_ws/src/mybotshop/hsky_worlds/README.md) |
| Pick and place a cube | Build with `--with-pick-place`, then follow the [Gazebo](../ros2_ws/src/mybotshop/hsky_pick_place/README.md) or [MuJoCo](../ros2_ws/src/mybotshop/hsky_mujoco/README.md#tabletop-pick-and-place) demo. |
| Plan and track a path | Build [MOLA](../ros2_ws/src/autonomy/mola/mola_build.md), add [navigation](../ros2_ws/src/autonomy/navigation_demo/navigation_demo_build.md) with `--with-navigation`, then follow the [navigation guide](../ros2_ws/src/autonomy/navigation_demo/README.md). |
| Inspect motion and sensors | [ROS 2 commands](ros2_common_commands.md) · [Wheel calibration](wheels_calibration/README.md) · [Gazebo contact troubleshooting](simulation/gazebo_ignition_friction_debug_README.md) |

## Trace the architecture

Open [system_architecture.html](system_architecture.html#system) in a browser from a local checkout so the source links resolve.

- Preview launch arguments for [Gazebo](system_architecture.html#startup/parameters/sim) or [MuJoCo](system_architecture.html#startup/parameters/mujoco).
- Trace [launch files](system_architecture.html#files) or follow velocity commands through [Gazebo](system_architecture.html#nodes/sim/mux) and [MuJoCo](system_architecture.html#nodes/mujoco/mux).
- Inspect [package dependencies](system_architecture.html#dependencies). Choose **Full workspace** to include third-party packages.

In the file, node and package views, press `/` to search, `Enter` to open a result and `Esc` to clear the filter.
**All connections** lists the matching relationships. After changing a manifest, refresh the embedded index with
`python3 documentation/scripts/update_package_map.py`. Add `--check` to check for stale data without writing.
