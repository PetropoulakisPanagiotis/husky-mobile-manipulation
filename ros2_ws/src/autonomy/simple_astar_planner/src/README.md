# Simple A* planner

This ROS 2 Humble C++ node plans XY paths on a `nav_msgs/OccupancyGrid` and
returns waypoints through `mrpt_nav_interfaces/srv/MakePlanTo`.

## Integrated planning

Follow the [navigation build guide](../../navigation_demo/navigation_demo_build.md)
and start the [Gazebo platform](../../navigation_demo/README.md#plan-in-simulation).
In a new terminal at the repository root, run

```bash
source documentation/scripts/source_repos.sh --backend gazebo --with-navigation
ros2 launch navigation_demo navigation_bringup.launch.py \
  mode:=sim sim_backend:=gazebo planner_backend:=simple_astar \
  start_controller:=false navigation_rviz:=true
```

The [integrated launch](../../navigation_demo/src/launch/navigation_bringup.launch.py)
selects `simple_astar_planner_node/make_plan_to` for GlobalPlanManager and passes
the shared `navigation/octomap/projected_map` topic to both nodes. The
[planner launch](launch/simple_astar.launch.py) requires `grid_topic`, sets
`grid_source` to `octomap` and loads the planning rectangle from
`hsky_robot_envelope`. The [node](src/simple_astar_planner_node.cpp) also
implements `mola`, `saved` and `combined` grid sources for custom deployments
outside this launch path.

## Search and final admission

The [shipped profile](config/simple_astar.yaml) selects
`search_collision_model: rectangle` and enables diagonal moves. A* uses an
octile heuristic, prevents diagonal corner cutting and checks a rectangular
footprint mask at each candidate cell using one of **eight edge headings**
spaced 45° apart in grid coordinates. The state contains only XY, so paths
that reach the same cell at different headings share one search cost.

The optional `search_collision_model: circle` uses orientation-independent
inflation cached by grid revision. With `search_circle_radius: -1.0` it uses
the circumscribed footprint radius plus `search_inflation_margin`. The C++
parameter declaration defaults to `circle` when no profile overrides it.

1. Line-of-sight simplification checks shortcuts at their actual heading in
   rectangle mode. The supplied profile then tries three Chaikin smoothing
   iterations and resamples at 0.05 m spacing.
2. The planner rechecks `map` to `base_footprint` TF. It rejects excessive
   motion, replaces the first XY sample with the accepted robot position and
   derives path yaw from outgoing translation.
3. With `final_footprint_validation_enabled: true`, the planner samples the
   **rectangular footprint at arbitrary yaw** on the input grid. It checks
   initial alignment, interpolated translation and yaw, and terminal rotation.
   Cell-center tests expand the rectangle by half a cell diagonal. Sampling
   bounds yaw change to 0.05 rad and center travel plus outer-corner travel
   from rotation to 0.025 m per interval.
4. If the smoothed candidate fails admission, the configured fallback retries
   the unsmoothed line-of-sight path within the same 5 s planning budget.

Keep final validation enabled for both search models. The node requires it
for rectangle search, smoothing and an undersized search circle. This sampled
grid check cannot account for execution error or newly arriving obstacles.

## Goal handoff

The planner checks rotation to the requested yaw at its executable endpoint.
With `append_exact_goal: true`, it appends the requested goal as metadata only
when the XY gap is within `max_exact_goal_append_distance` (0.075 m).
[GlobalPlanManager](../../navigation_demo/src/config/global_plan_manager.yaml)
uses `remove_appended_exact_goal: true` and
`terminal_goal_connection_max_distance: 0.075`. It removes the metadata XY
and assigns the requested yaw to the preceding pose. Integrated bringup
requires both switches enabled. Evaluate mission accuracy against the
requested goal separately from controller error to the executable endpoint.
