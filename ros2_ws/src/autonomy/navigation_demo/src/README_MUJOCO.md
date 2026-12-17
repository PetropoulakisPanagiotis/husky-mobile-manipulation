# MuJoCo navigation bringup

This example uses MuJoCo 4, ground-truth odometry and Twist Mux. Both simulators
share the same planners, controllers and mapping stack.

## Select the simulator

`mode:=sim` still selects simulation time. `sim_backend:=mujoco` selects the
MuJoCo MOLA defaults, without changing planner/controller/safety settings.
Navigation defaults to `mode:=sim sim_backend:=gazebo` in the `/husky` namespace.
MuJoCo selection requires `mode:=sim`.

`bringup.configs.mola: auto` selects `mola_config.yaml` for Gazebo and
`mola_config_mujoco.yaml` for MuJoCo. An explicit `configs.mola` file (including
`package://...`) always wins. For older custom bringup YAMLs with
`configs.mola: mola_config.yaml`, switch that key to `auto` to enable selection.
The CLI backend argument overrides `bringup.sim_backend` in the YAML.

The MuJoCo MOLA config uses `base_config: mola_config.yaml` (relative to its
own directory) and overrides only four sensor-related values: no IMU LIO,
no IMU gravity prior, `MotionCompensationMethod::None`, and
`ignore_no_point_stamps: true`. This matches the instantaneous XYZ scans of
both built-in LiDAR backends (GPU and CPU), with no synthetic per-point timestamps.
The simulated range noise is configurable (`lidar_noise_stddev`, default 0.01 m;
`lidar_noise_seed`, default 0) and does not model sequential spinning scan
distortion. The existing GICP tuning and planar-motion constraint are retained. The wrapper supports one base file,
merging the `mola`, `mola_pipeline`, and `mola_env` mappings by key; no nested
base configurations. Verify the installed MOLA supports the flags (checked
against upstream [3.1.0 launch](https://github.com/MOLAorg/mola_lidar_odometry/blob/3.1.0/ros2-launchs/ros2-lidar-odometry.launch.py)
and [GICP pipeline](https://github.com/MOLAorg/mola_lidar_odometry/blob/3.1.0/pipelines/lidar3d-gicp.yaml)).

MOLA uses the external `odom -> base_forward_link` TF as its odometry ingress
and publishes `map -> odom`. `odom_topic_name` remains empty to avoid duplicate
odometry observations. The controller independently reads `localization/odometry`.

For simulation the default `bringup.shared_map.conservative_grid.unknown_is_obstacle`
value of `auto` converts unknown cells to free. Choose goals in observed free
space. Set this key to `true` in a custom profile to block unknown cells.
See the [navigation guide](../README.md#map-and-command-routing) for command routing.

## Local smoke test (not yet a validated navigation result)

Follow the [separate navigation build guide](../navigation_demo_build.md).
Use fresh terminals at the repository root with the same ROS domain and DDS settings. Verify that `navigation_demo`,
`mola_lidar_odometry`, both planners, `octomap_server`, `nav2_collision_monitor`,
`nav2_lifecycle_manager`, and platform packages resolve in the intended overlays.
The existing CMake install rule includes both config YAMLs and launch files.

Terminal 1 (default namespace, GT odometry, Twist Mux):

```bash
source documentation/scripts/source_repos.sh --backend mujoco --with-navigation
ros2 launch hsky_mujoco mujoco_united.launch.py \
  namespace:=/husky world:=cafe odom_mode:=ground_truth \
  use_twist_mux:=true use_rviz:=false
```

Terminal 2 (default bringup namespace `husky`):

```bash
source documentation/scripts/source_repos.sh --backend mujoco --with-navigation
ros2 launch navigation_demo navigation_bringup.launch.py \
  mode:=sim sim_backend:=mujoco planner_backend:=simple_astar \
  controller_backend:=adaptive_pure_pursuit safety_mode:=direct \
  navigation_rviz:=true
```

For fully headless use, add `headless:=true` to the platform command, keep
`use_rviz:=false`, and set `navigation_rviz:=false` for navigation. The shared
bringup defaults disable the MOLA GUI and MOLA RViz. For another namespace,
set the platform namespace and `bringup.namespace` in a custom copy of the
bringup YAML (pass its absolute path via `config_file:=...`).

Before enabling the controller, require live `/clock`, canonical odometry,
filtered Ouster cloud, fused obstacle cloud, robot envelope and both grids.
Suggested startup budget: 60 wall-clock seconds after platform startup.
In a third terminal inspect the graph and current TF. Also verify transforms at
the cloud timestamps, which a latest-transform lookup alone cannot check.

```bash
source documentation/scripts/source_repos.sh --backend mujoco --with-navigation
NS=/husky
ros2 topic info -v "$NS/platform/cmd_vel_unstamped"
ros2 topic info -v "$NS/sensors/lidar/ouster/points_downsampled"
ros2 topic info -v "$NS/sensors/lidar/fused/points_obstacles"
timeout 15s ros2 topic echo "$NS/localization/odometry" --once
timeout 15s ros2 topic echo "$NS/navigation/octomap/projected_map_raw" --once --field info
timeout 15s ros2 topic echo "$NS/navigation/octomap/projected_map" --once --field info
ros2 run tf2_ros tf2_echo map base_forward_link --ros-args \
  -r /tf:="$NS/tf" -r /tf_static:="$NS/tf_static" -p use_sim_time:=true
```

Check that the MuJoCo MOLA config is selected and its pipeline environment
contains `MOLA_IGNORE_NO_POINT_STAMPS=true`. With the profile described above
(LIO/gravity correction disabled, deskew `None`), no IMU publisher is required.
Check that MOLA initializes with live XYZ-only downsampled scans, that
`map -> odom` and local `odom -> base_forward_link` are present with single
owners, and that the platform command has only Twist Mux as
publisher. Verify nonempty, updating raw and planner grids and that the robot
and obstacles agree visually. `tf2_echo` runs until interrupted. The
controller starts disabled. Choose a short reachable goal in observed free space
in Café via RViz **2D Goal Pose** (topic `navigation/goal_pose`, frame `map`), or
publish a PoseStamped to that topic in headless mode. Wait for the controller
to accept a valid `navigation/global_plan` and inspect `navigation/global_path`.
Only then enable execution in the RViz panel or run the following in the
third terminal after stopping `tf2_echo` with Ctrl+C.

```bash
ros2 service call /husky/navigation_controller/start std_srvs/srv/Trigger '{}'
```

Check that START succeeds and observe controller tracking and completion.
Suggested budget: 120 wall-clock seconds for a short goal, with sim speed and
actual distance recorded. Existing final tolerances: APP position 0.12 m,
nonlinear pose 0.10 m; both yaw 0.10472 rad, stopped speed 0.02 m/s and angular
speed 0.03 rad/s. Check no robot-obstacle contact, final zero platform command,
and no unintended motion after cancel. Cancel on `navigation/cancel_goal`
(std_msgs/Empty); stop on `navigation_controller/stop` (std_srvs/Trigger).

Repeat with `safety_mode:=full`, checking the final command remains
`navigation_controller/cmd_vel` and that the fused obstacle input guard sends
zero when obstacle observations go stale while simulation time advances (source
timeout 0.5 s plus processing latency). Direct mode is for controlled simulation
only; it does not exercise this safety guard. Then test `planner_backend:=state_lattice`
and `controller_backend:=nonlinear_pose` without changing tuning. Check headless
and graphical starts, pause/resume, and restart navigation after a world reset
to avoid retaining invalid map/plan history. Independent simulators need separate
ROS domains because the pinned bridge publishes a global `/clock`.

## Offline launch test

```bash
python3 ros2_ws/src/autonomy/navigation_demo/src/test/test_planner_backend_selection_without_ros.py
```

To run the same check in the built MuJoCo navigation workspace, start in a fresh terminal at the repository root.

```bash
source documentation/scripts/source_repos.sh --backend mujoco --with-navigation
cd ros2_ws/src/autonomy/navigation_demo
colcon --log-base log/mujoco test --build-base build/mujoco --install-base install/mujoco \
  --packages-select navigation_demo \
  --ctest-args -R '^navigation_planner_backend_selection$' \
  --event-handlers console_direct+
colcon --log-base log/mujoco test-result --test-result-base build/mujoco --verbose
```

The mocked launch test covers Gazebo and MuJoCo selection, explicit overrides,
MOLA sensor settings and TF ingress, mode-specific grid policy and direct/full
command routing. Live MOLA, DDS, navigation and command filtering need separate simulator tests.
