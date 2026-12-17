# Husky State Lattice Planner

This ROS 2 Humble C++ planner searches continuous poses using A* with discrete
grid, heading and gear labels. It provides the same
`mrpt_nav_interfaces/srv/MakePlanTo` service type as
[Simple A*](../simple_astar_planner/src/README.md). Planning runs independently
of the Nav2 planner server.

## Integrated planning

Follow the [navigation build guide](../navigation_demo/navigation_demo_build.md)
and start the [Gazebo platform](../navigation_demo/README.md#plan-in-simulation).
From the repository root in another terminal, launch navigation with the
controller omitted.

```bash
source documentation/scripts/source_repos.sh --backend gazebo --with-navigation
ros2 launch navigation_demo navigation_bringup.launch.py \
  mode:=sim sim_backend:=gazebo planner_backend:=state_lattice \
  start_controller:=false navigation_rviz:=true
```

Keep `bringup.start.planner: true` and `bringup.start.global_plan_manager: true`.
To persist the selection, set `bringup.planner.backend` to `state_lattice` in
the [bringup profile](../navigation_demo/src/config/navigation_bringup.yaml).
The [launcher](../navigation_demo/src/launch/navigation_bringup.launch.py)
overrides the manager's standalone `planner_service` with the service from
[state_lattice.yaml](config/state_lattice.yaml). It also supplies the shared
grid and planning footprint. Run only one provider for that service.

Check the manager selection and service type from another sourced terminal.

```bash
ros2 param get /husky/global_plan_manager planner_service
ros2 service type /husky/husky_state_lattice_planner_node/make_plan_to
```

Expect `husky_state_lattice_planner_node/make_plan_to` and
`mrpt_nav_interfaces/srv/MakePlanTo`. Once the grid and TF are ready, choose
a goal in observed free space. Inspect the path and manager status in the
[planning-only workflow](../navigation_demo/README.md#plan-in-simulation).
The manager can reject a response during its own path and footprint checks.

## Search and collision checks

- The [search](include/husky_state_lattice_planner/lattice_search.hpp) stores
  immutable parent and motion records. A better route to a label gets a new
  record. Merging nearby poses in the same label can discard feasible routes.
- The shipped profile uses 32 heading bins, straight segments and
  [constant-curvature arcs](include/husky_state_lattice_planner/primitives.hpp)
  in forward and reverse. Arc radii are 0.50, 0.75 and 1.05 m. Reversing,
  curvature and gear changes carry penalties. Every primitive translates.
- Launch loads the planning rectangle from `hsky_robot_envelope`. The planner
  adds 0.025 m padding and checks the rectangle against grid-cell squares
  along each arc. Sampling bounds center travel plus outer-corner travel
  from rotation. A half-interval margin covers motion between samples.
- The [ROS node](src/lattice_planner_node.cpp) takes a grid snapshot. If the
  grid changes, it checks the sampled path against the newer grid. It allows
  up to three admission attempts within the request budget.
- The final pose must be within 0.055 m and 0.05 rad of the target. An optional
  terminal connection uses a checked straight segment or arc. With
  `append_exact_goal: true`, the exact target follows as metadata.
  [GlobalPlanManager](../navigation_demo/src/config/global_plan_manager.yaml)
  uses `remove_appended_exact_goal: true` to retain the executable endpoint XY
  and copy the requested yaw. Both profiles limit the metadata gap to 0.075 m.

A tight corner that requires a stationary turn may have no solution. The
controller can still perform separate terminal yaw correction. Geometric
curvature and footprint checks alone cannot predict tracking error, slip,
payload clearance or braking distance.

## External planner only

Use a separate process only when another launch or test supplies the
`navigation/octomap/projected_map` grid, clock and `map` to `base_footprint`
TF. In a sourced simulation terminal, the following starts just the planner.

```bash
ros2 launch husky_state_lattice_planner state_lattice.launch.py \
  mode:=sim namespace:=husky use_namespace:=true use_namespaced_tf:=true
```

If navigation still owns the manager, set `bringup.start.planner: false`
**only for this external arrangement** and keep `planner_backend:=state_lattice`.
The manager still uses the selected backend profile. Match the external
service, namespace, TF, clock, grid, envelope and endpoint conventions.

## Offline core tests

From the repository root, run the geometric regression suite without ROS.

```bash
cd ros2_ws/src/autonomy/husky_state_lattice_planner
g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Iinclude \
  test/test_lattice_core.cpp -o /tmp/test_husky_lattice
/tmp/test_husky_lattice
```

The [suite](test/test_lattice_core.cpp) exercises geometry, search and
reconstruction. Use the build guide's workspace command with `--test` for
package tests. Verify live TF, grid updates, controller tracking and stopping
separately in the selected simulator.
