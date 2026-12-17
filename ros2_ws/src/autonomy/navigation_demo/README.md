# Husky navigation in Gazebo and MuJoCo

The [integrated launch](src/launch/navigation_bringup.launch.py) starts MOLA,
OctoMap, the shared occupancy grid, one planner and GlobalPlanManager.
The controller and its command filters are optional. Follow the [build guide](navigation_demo_build.md)
to build the MOLA overlay and the separate navigation workspace for ROS 2 Humble.
Start the simulator before launching navigation.

## Plan in simulation

From the repository root, use a fresh terminal for each block. This example
assumes a Gazebo build with navigation. For MuJoCo, follow the
[MuJoCo procedure](src/README_MUJOCO.md).

```bash
source documentation/scripts/source_repos.sh --backend gazebo --with-navigation
ros2 launch hsky_gazebo fortress_united.launch.py use_rviz:=false
```

```bash
source documentation/scripts/source_repos.sh --backend gazebo --with-navigation
ros2 launch navigation_demo navigation_bringup.launch.py \
  mode:=sim sim_backend:=gazebo planner_backend:=simple_astar \
  start_controller:=false navigation_rviz:=true
```

Wait for an updating grid and a fresh transform from `map` to `base_footprint`.
Set a **2D Goal Pose** in observed free space. Inspect the path and
`/husky/navigation/global_plan_status`. With `start_controller:=false` this launch
omits the controller, Collision Monitor and release limiter. Other command
sources on the platform remain independent.

## Select a planner and controller

Launch arguments override the [bringup profile](src/config/navigation_bringup.yaml)
at startup. Pass an absolute path via `config_file` to use a custom profile.
Names below are relative to the robot namespace, which defaults to `/husky`.

| Argument | Default | Alternative |
| --- | --- | --- |
| `planner_backend` | [`simple_astar`](../simple_astar_planner/src/README.md) | [`state_lattice`](../husky_state_lattice_planner/README.md) |
| `controller_backend` | [`adaptive_pure_pursuit`](src/config/adaptive_pure_pursuit_safe.yaml) | [`nonlinear_pose`](src/README_NONLINEAR_POSE_TRACKER.md) |

Keep `bringup.start.planner` enabled for either backend. The launcher passes the
selected planner's `planner_service` to [GlobalPlanManager](src/config/global_plan_manager.yaml)
along with the shared grid and planning footprint. Both planners append the
requested goal as metadata. The manager removes that waypoint, keeps its yaw
and can accept an executable endpoint up to 0.075 m from the requested XY.
Controller completion reports estimated error to that endpoint. Measure
mission accuracy against the original goal separately.

To test tracking in simulation, stop the planning-only launch and relaunch
with `start_controller:=true safety_mode:=full`. The shipped profile keeps
`bringup.controller.enabled_at_startup: false`. Check the obstacle source and
command chain, set a goal and wait for an accepted plan before pressing
**Start controller** in the RViz **Navigation Controller** panel. Both controllers require
fresh TF and odometry. See the [controller interfaces](src/README_NAVIGATION_CONTROLLER_MIGRATION.md)
for diagnostics, completion and stop services.

## Map and command routing

MOLA and OctoMap share `sensors/lidar/ouster/points_downsampled`. The grid
converter reads `navigation/octomap/projected_map_raw` and publishes
`navigation/octomap/projected_map` for planning, manager checks and controller
rotation checks. Once the converter replaces unknown values, downstream
components cannot distinguish those cells from observed ones. With the shipped
profile, `bringup.shared_map.conservative_grid.unknown_is_obstacle: auto` converts
unknown cells to free in both simulators. Set it to `true` in a custom profile
to treat them as occupied. Inspect both grids when comparing runs.

Choose `safety_mode` independently of the grid policy. The integrated launch and
[standalone controller](src/launch/navigation_controller.launch.py) both resolve
`auto` to `direct` in simulation. The final velocity topic remains
`navigation_controller/cmd_vel` for the platform command arbiter.

| Mode | Command path |
| --- | --- |
| `direct` | Controller publishes directly to the final topic |
| `limiter` | Release limiter filters the controller output |
| `full` | Collision Monitor filters the controller output before the release limiter |

In `full`, the limiter checks obstacle cloud age, clock progress and TF.
Check for an updating `sensors/lidar/fused/points_obstacles` cloud and a
matching planning footprint before starting the controller. An expired
observation should hold the output at zero. The manager's grid-triggered and
Collision Monitor-triggered replanning are separate options, both disabled in
the supplied manager profile. [Rotation checks](src/README_ROTATION_SAFETY.md)
sample the footprint during in-place turns. They cannot establish clearance
along the entire driven path.

[Archived Simple A* migration notes](archive/README_SIMPLE_ASTAR_ONLY.md)
