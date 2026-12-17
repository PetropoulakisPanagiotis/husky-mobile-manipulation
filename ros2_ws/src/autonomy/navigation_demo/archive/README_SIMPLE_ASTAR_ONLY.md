# Archived Simple A* refactor notes

> **Historical snapshot only.** The launch instructions, removed options and
> defaults below describe an earlier version of `navigation_demo`. For the active
> stack use the [navigation guide](../README.md), [build instructions](../navigation_demo_build.md)
> and [MuJoCo procedure](../src/README_MUJOCO.md).

This refactor covered `navigation_demo` on the former `autonomy` branch.
It left the separate `simple_astar_planner` package unchanged.

## Data / execution chain

```text
Ouster filtered cloud -> OctoMap -> raw OccupancyGrid
                                   -> conservative_occupancy_grid
                                   -> /husky/navigation/octomap/projected_map
                                   -> Simple A* (separate package)
                                   -> MakePlanTo service
                                   -> GlobalPlanManager
                                   -> navigation/global_plan (IDs + Path)
                                   -> Adaptive Pure Pursuit
                                   -> selected local velocity safety chain
```

The manager remains responsible for goals, plan ID, admission, replanning, timeout and controller handover. Simple A* alone owns path search. APP alone owns final base-motion control. This change does not add any autonomous loading/transport verification.

## LiDAR topics

Start the simulator before navigation to publish filtered LiDAR topics.
Full mode also requires a live obstacle cloud from the fusion pipeline. A shared custom sensor configuration can be selected on both
platform and Navigation with the same `post_fusion_cleanup_config`. To select
a particular live topic, pass the same `obstacle_cloud_topic` to both launch
commands. That explicit name takes precedence over an Obstacle Filter preset.
Navigation also accepts a Safety input override in its own YAML for existing
external publishers.

For a custom envelope, set `bringup.configs.robot_envelope` to the file used by
the platform. Relative paths resolve under `hsky_robot_envelope/config/`.
Absolute, home-relative, and `package://` paths also work.
The manager, selected planner and controller use its planning footprint. The
normal Collision Monitor launch uses the same Envelope's published planning
footprint Topic.

Set `shared_map.input_cloud_topic` in `config/navigation_bringup.yaml` to
change the Ouster input for MOLA and OctoMap together. Set
`shared_map.raw_grid_topic` to change the shared connection from OctoMap to the
conservative grid converter. The bringup reads the selected OctoMap config once
and applies that configuration to the publisher. Shared Topic names can be
relative or absolute. Tracking uses the manager's grid policy and footprint
when connecting to an existing manager too.

`navigation_controller.launch.py` selects the tracking algorithm and uses
`collision_monitor.launch.py` for the velocity chain in `limiter` and `full`
modes. Both full-mode entries use the same Collision Monitor arguments and
limiter acceleration limits. To override the Approach footprint Topic, set
`safety.collision_monitor_footprint_topic` or declare that Topic in a custom
Collision Monitor YAML, in that order. The composed `limiter` and `full` modes
use the selected release limiter without waiting for HOLD by default. To use the
manager's protective HOLD, enable its Collision Monitor replanning and release
gate in `global_plan_manager.yaml` with `full` Safety. A missing or expired HOLD
heartbeat keeps the limiter output at exact zero.

Full mode also requires a usable observation from the exact PointCloud2
source configured in Collision Monitor. The limiter checks the source's ROS
stamp, receipt age and TF using the monitor's frames and `source_timeout`.
Missing, stale, future-dated and untransformable observations hold zero. A
paused or missing simulation clock holds zero. A new, valid, empty cloud can
release motion, and acceleration remains bounded by the selected controller
limits. Limiter-only and Direct modes do not require this observation.
Conservative Grid and release-limiter parameters owned by their processing
loops are fixed at startup. Change their configuration and restart to apply
a new value.

Both Safety chains stand behind the same mux-facing final Twist endpoint.
A shared relative or absolute Topic works across modes. Standalone Controller
launch accepts `final_cmd_vel_topic` as an override for all three modes.
In the combined launch, the selected controller YAML and the safety profile
must agree on this final Topic.

The GlobalPlanManager profile owns Goal, GlobalPlan, and its RViz Path mirror.
The selected controller profile owns Start, Stop, and controller feedback.
Optional `bringup.interfaces` entries override the shared Goal, Plan, Path,
Start and Stop endpoints. The launch forwards the selected names to the
controller, recorder, and RViz where applicable. The default RViz configuration
takes the raw and conservative Grid endpoints from `shared_map` separately.
Its Robot Description uses the selected Namespace, and its planning Footprint
follows the selected Envelope. The viewer uses the same Obstacle Cloud as Full
Safety unless `visualization.local_obstacles_topic` chooses another source.
An explicitly empty display override disables that display.

All topics below are relative to the robot namespace.

| Topic | Meaning / consumer |
|---|---|
| `sensors/lidar/ouster/points_raw` | Original Ouster PointCloud2 input |
| `sensors/lidar/ouster/points_self_filtered` | Full-density SelfMask output, preserving original records and sensor frame for inspection |
| `sensors/lidar/ouster/points_downsampled` | SelfMask plus representative-point Voxel output; MOLA, OctoMap, and Fusion input |
| `sensors/lidar/hokuyo/scan_raw` | Original Hokuyo LaserScan input |
| `sensors/lidar/hokuyo/scan_self_filtered` | Self-filtered LaserScan |
| `sensors/lidar/hokuyo/points_self_filtered` | Self-filtered projected cloud used by Fusion |
| `sensors/lidar/fused/points_merged` | Synchronized, transformed, concatenated XYZ cloud before obstacle cleanup |
| `sensors/lidar/fused/points_obstacles` | Envelope, ROI, Height, and Voxel cleanup output; Collision Monitor (`safety_mode=full`) and optional obstacle visualization |

The composed processing chain feeds Fusion from `points_downsampled`. MOLA and
OctoMap consume that same Ouster output; ground and original Ouster fields remain
available there. The full self-filtered output remains available for inspection.
Planner OccupancyGrid topics, IMU topics, and TF frames retain their existing
interfaces.

## Removed

- Backends and launch files for MRPT TPS-A* and Nav2 Smac State Lattice.
- Their adapter, costmap, trajectory-generator, plotting, saved-map alignment and obsolete launch/config files.
- Unused planner point-cloud adapter/visualization-grid executables and build targets.
- Runtime dependencies for those two removed planners.
- `planner_backend` and `smac_lattice_file` launch switches.

## Changed

| Former location | New location / treatment |
|---|---|
| `config/tps_astar_config.yaml` (mixed manager + planner settings) | `config/global_plan_manager.yaml` (only the `global_plan_manager` mapping) |
| `remove_tps_appended_exact_goal` manager parameter | `remove_appended_exact_goal` (same behavior, intentionally renamed) |
| `rviz/tps_planning.rviz` | `rviz/navigation.rviz` (same visual content) |
| Planner service formerly selected by backend | `simple_astar_planner_node/make_plan_to` in manager config; cross-checked against Simple A* YAML |
| `navigation_bringup.yaml` | One planner, one manager file, no backend selector |

**Breaking change:** custom configurations referencing the removed files, launch switches or old `remove_tps_appended_exact_goal` parameter must be migrated. The old manager parameter name is intentionally *not* accepted as an alias. Public command/plan/completion topics retain their names.

**ROS interface note:** `mrpt_nav_interfaces/srv/MakePlanTo` and `mrpt_msgs` must remain installed. Your Simple A* currently uses these *message/service definitions*, even though the MRPT TPS-A* planner executable is removed.

## Exact-goal endpoint convention

`simple_astar_planner` on `autonomy` has `append_exact_goal: true`. This makes the final exact requested goal a **metadata** waypoint, while the preceding point is the collision-validated executable endpoint. GlobalPlanManager uses `remove_appended_exact_goal: true` to strip the final metadata waypoint and transfer the requested goal yaw onto the preceding endpoint.

Launch now **rejects** a mismatch between those two switches instead of silently sending an incompatible path. `terminal_goal_connection_max_distance: 0.075` must agree with Simple A*'s `max_exact_goal_append_distance: 0.075` (verify effective parameters).

**Important limitation not changed by this cleanup:** APP measures its final XY error relative to the adjusted executable endpoint, not the original requested goal XY. The true requested-goal error can therefore be larger than the reported APP endpoint error by up to the allowed connection gap. Do not interpret APP success as 10 cm verified accuracy to the original mission target without a separate goal-frame verification.

## Build and run (ROS 2 Humble)

Source the workspace containing the platform and Navigation packages, including
`mola_lidar_odometry`, `hsky_robot_envelope` and the selected planner.
Navigation uses `hsky_self_filtering_ros` for its optional Topic Rate Monitor.

Follow the [navigation build guide](../navigation_demo_build.md) to prepare MOLA and the platform dependencies. From the repository root in a fresh terminal, for Gazebo run

```bash
bash documentation/installation_scripts/04_build_husky_workspace.sh --backend gazebo --with-navigation
source documentation/scripts/source_repos.sh --backend gazebo --with-navigation

ros2 pkg prefix simple_astar_planner
ros2 interface show navigation_demo/msg/ControllerCompletion
ros2 launch navigation_demo navigation_bringup.launch.py mode:=sim sim_backend:=gazebo
```

With the stack running, check the service and manager in another terminal.

```bash
source documentation/scripts/source_repos.sh --backend gazebo --with-navigation
ros2 service type /husky/simple_astar_planner_node/make_plan_to
ros2 param get /husky/global_plan_manager planner_service
```

You should see **one Simple A*** planner node and **one GlobalPlanManager**. Do not leave an older separately launched TPS-A*, Smac, or manager instance running concurrently.

## Safety / verification

Start requires a valid goal or plan, a fresh transform from the base frame to the
plan frame, and fresh odometry when the controller requires it. If Start rejects
the request, bring up the missing input and then retry.

Controller configuration is set at startup through the selected parameter YAML
and launch overrides. Restart the controller after changing these settings.
Both tracking backends send a final zero Twist before closing their ROS context.

The historical profile used `safety.mode: direct`, `unknown_is_obstacle: false`
and `grid_path_replanning_enabled: false`. Use the [current navigation guide](../README.md)
for simulator defaults and checks.
