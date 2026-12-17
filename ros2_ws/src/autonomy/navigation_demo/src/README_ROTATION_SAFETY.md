# Live-grid rotation checks

Both controllers use the [shared ROS wrapper](scripts/adaptive_pure_pursuit.py)
to check in-place turns against the live grid. Path-heading alignment is
optional. Terminal goal and recovery turns have separate authorization.

## Path-heading alignment

1. With automatic path alignment enabled, the core enters
   `WAITING_FOR_ALIGNMENT_SAFETY` and commands a bounded stop.
2. The ROS wrapper confirms standstill using fresh, distinct odometry samples
   and the configured dwell time.
3. It checks the sampled footprint against `navigation/octomap/projected_map`.
   A stale grid, missing transform or out-of-bounds footprint blocks the turn.
4. After authorization, the wrapper checks the remaining turn on each control cycle.
5. On failure it commands zero and latches `ALIGNMENT_BLOCKED_WAITING_FOR_REPLAN`
   for the current plan. After stop confirmation it publishes the plan ID on
   `navigation_controller/general_replan_request` at most once per second.
6. GlobalPlanManager ignores stale requests and requests a fresh plan for an
   active matching ID. The controller waits for a new plan generation.

## Goal and recovery turns

Before `ALIGNING_GOAL_YAW` or `TERMINAL_RECOVERY_ALIGN`, the controller
requires distinct fresh odometry samples confirming standstill over a dwell
period and a clear rotation sweep. It checks clearance again before each
active turn command. It also checks estimated braking motion using measured
and commanded angular velocity. Disabling automatic path alignment leaves
these checks active. Measure stopping behavior separately in each simulator.

## Shared footprint

The [integrated launch](launch/navigation_bringup.launch.py) uses the
`hsky_robot_envelope` planning rectangle for the selected planner, manager
and controller. The standalone [controller launch](launch/navigation_controller.launch.py)
also loads that rectangle. Match the platform envelope when using a custom file.

The integrated controller receives the shared grid topic, manager occupancy
threshold and unknown-cell policy. The [simulation default](../README.md#map-and-command-routing)
converts unknown cells to free before these checks. To block them, set
`bringup.shared_map.conservative_grid.unknown_is_obstacle` to `true`.

The [rotation checker](scripts/adaptive_pure_pursuit_collision.py) expands
the rectangle by half a cell diagonal when checking occupied cell centers.
It samples at `rotation_max_angular_step` or more finely based on cell
resolution and footprint radius.

## Tests

Run from the repository root without ROS installed.

```bash
cd ros2_ws/src/autonomy/navigation_demo/src
PYTHONPATH=scripts python3 -m pytest -q \
  test/test_rotation_sweep_collision.py \
  test/test_adaptive_pure_pursuit_core_circle_sim.py
```

## Limits of the checks

- In-place alignment checks cover the sampled turn. They cannot establish
  clearance throughout moving path tracking or detect unobserved obstacles.
- Exercise stale-grid, stale-TF, blocked rotation and repeated replan cases
  in simulation. Check Collision Monitor behavior, braking distance,
  the footprint and localization against the simulated scene.
- Replanning the same XY-only A* path does not guarantee the next rotation is
  feasible. A heading-aware planner or a recovery policy is required if the
  planner repeatedly returns an infeasible route.
