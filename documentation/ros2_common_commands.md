# ROS 2 commands for Husky simulation

Start at the root of `husky-mobile-manipulation` in each fresh Bash terminal.
Complete the [installation](installation_scripts/README.md) first.

## Select the simulation build

Match the simulator’s backend and [ROS settings](scripts/README.md#local-simulation-dds-profile).
If you used the single-host profile, first run `source documentation/bashrc_examples/bashrc_example_ros`
in every terminal. Adding it only to the CLI can switch the CLI to a different DDS domain.

```bash
source documentation/scripts/source_repos.sh --backend gazebo
export ROBOT_NS=/husky
```

Use `mujoco` or `all` in place of `gazebo` if that matches script 04.
Add `--with-navigation` when using a navigation build. Change `ROBOT_NS`
to match a custom launch namespace. This variable is for CLI queries
and does not change the launch configuration.

## Start a simulator

Launch one simulator in the first terminal. For
[Gazebo Fortress](../ros2_ws/src/mybotshop/hsky_gazebo/README.md), run

```bash
ros2 launch hsky_gazebo fortress_united.launch.py
```

For [MuJoCo 4](../ros2_ws/src/mybotshop/hsky_mujoco/README.md), run

```bash
ros2 launch hsky_mujoco mujoco_united.launch.py
```

For CPU lidar in MuJoCo, append `lidar_backend:=cpu`. On supported
hybrid-GPU systems the Bash example provides `nvidia-run`. Prefix the
launch command with it to request NVIDIA rendering offload.

For navigation or manipulation, use the launch sequence in the
[navigation guide](../ros2_ws/src/autonomy/navigation_demo/README.md) or
[pick-and-place guide](../ros2_ws/src/mybotshop/hsky_pick_place/README.md).
The default navigation model has a fixed arm and gripper.

## Inspect the ROS graph

Repeat the [terminal setup](#select-the-simulation-build) in a second
terminal. Check for a clock sample and identify publishers, subscribers and
their QoS settings.

```bash
ros2 node list
ros2 topic list
ros2 service list
ros2 action list
ros2 topic info /clock -v
ros2 topic echo --once /clock
ros2 topic info "$ROBOT_NS/platform/joint_states" -v
ros2 topic echo --once "$ROBOT_NS/localization/odometry"
```

Both simulators use the following raw lidar topics with the default sensor
settings. `ros2 topic hz` reports the receiving subscriber's rate. Stop it
with **Ctrl+C** before running the next query.

```bash
ros2 topic info "$ROBOT_NS/sensors/lidar/hokuyo/scan_raw" -v
ros2 topic hz "$ROBOT_NS/sensors/lidar/ouster/points_raw"
```

A listed topic alone does not establish that it carries data. If a query
waits, check that the simulation is running, the namespace matches and the
publisher and subscriber QoS settings are compatible.

## Inspect transforms

The simulator launches remap TF topics into the robot namespace. Frame
identifiers remain unprefixed. With `tf2_tools` installed, generate a PDF
of the observed frame tree in the current directory.

```bash
ros2 run tf2_tools view_frames --ros-args \
  -r "/tf:=$ROBOT_NS/tf" -r "/tf_static:=$ROBOT_NS/tf_static"
```

To inspect the pose of `base_forward_link` in `odom`, run

```bash
ros2 run tf2_ros tf2_echo odom base_forward_link --ros-args \
  -r "/tf:=$ROBOT_NS/tf" -r "/tf_static:=$ROBOT_NS/tf_static"
```

## Inspect controllers

With the `ros2 control` CLI installed, list the controller states and
interfaces exposed by the simulator.

```bash
ros2 control list_controllers -c "$ROBOT_NS/controller_manager"
ros2 control list_hardware_interfaces -c "$ROBOT_NS/controller_manager"
```

## Inspect Gazebo timing

For Fortress, identify the active world's statistics topic, then replace
`WORLD_NAME` with that world's name to inspect simulation time and real-time
factor.

```bash
ign topic -l | grep /stats
ign topic -e -t /world/WORLD_NAME/stats
```

## Stop a simulation

First press **Ctrl+C** in each launch terminal. If a process remains, use its
PID to find its process group, then preview that group with the
[cleanup helper](scripts/ros2_clean.sh). Substitute the actual numeric PID
and PGID.

```bash
ps -o pid,pgid,args -p PID
bash documentation/scripts/ros2_clean.sh --dry-run --pgid PGID
```

Only if every listed member belongs to the intended launch, run
`bash documentation/scripts/ros2_clean.sh --pgid PGID` as the same user.
The helper signals the entire group and can escalate from SIGINT to SIGTERM
and SIGKILL.
