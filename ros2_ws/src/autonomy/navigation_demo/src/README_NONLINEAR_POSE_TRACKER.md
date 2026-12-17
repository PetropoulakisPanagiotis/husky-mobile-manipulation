# Nonlinear pose tracking

The [nonlinear controller](scripts/nonlinear_pose_tracker.py) uses the same
[ROS interfaces](README_NAVIGATION_CONTROLLER_MIGRATION.md), plan supervision
and terminal recovery as Adaptive Pure Pursuit. Its [tracking core](scripts/nonlinear_pose_tracker_core.py)
changes moving-path feedback and adds a progress watchdog.

## Select the controller

Follow the [navigation guide](../README.md) to build the overlays, start
Gazebo and check planning. Stop the planning-only navigation launch before
running this example from the repository root.

```bash
source documentation/scripts/source_repos.sh --backend gazebo --with-navigation
ros2 launch navigation_demo navigation_bringup.launch.py \
  mode:=sim sim_backend:=gazebo planner_backend:=state_lattice \
  controller_backend:=nonlinear_pose safety_mode:=full navigation_rviz:=true
```

Planner selection is independent. To persist the controller selection, set
`bringup.controller.backend` to `nonlinear_pose`. Verify the live obstacle
cloud and controller status, set a goal and wait for an accepted plan before
enabling execution in simulation. Run one controller per command chain.

## Effective parameters

The [shipped profile](config/nonlinear_pose_tracker.yaml) overrides the
[Python class defaults](scripts/nonlinear_pose_tracker_core.py) at startup.
Check the installed profile and any launch overrides before comparing runs.

| Parameter | Shipped YAML | Class default | Unit |
| --- | ---: | ---: | --- |
| `nonlinear_longitudinal_gain` | 0.85 | 0.80 | s⁻¹ |
| `nonlinear_lateral_gain` | 6.00 | 6.00 | m⁻² |
| `nonlinear_heading_damping` | 0.90 | 0.90 | dimensionless |
| `nonlinear_min_moving_turn_radius` | 0.50 | 0.45 | m |
| `nonlinear_negative_longitudinal_limit_fraction` | 0.50 | 0.50 | dimensionless |
| `nonlinear_progress_min_reference_speed` | 0.125 | 0.05 | m/s |

The 0.50 m moving-command radius matches `minimum_turn_radius_m` in the
[lattice profile](../../husky_state_lattice_planner/config/state_lattice.yaml).
The actual skid-steer radius depends on robot and terrain response. The
profile permits reverse travel and disables ordinary path-alignment pivots.
Goal and recovery rotations still require measured-stop and live-grid checks.

## Moving-path feedback

The reference pose `(xr, yr, psir)` is the accepted projection on the path.
For robot pose `(x, y, psi)`, the body-frame errors are

```text
ex   =  cos(psi)*(xr-x) + sin(psi)*(yr-y)
ey   = -sin(psi)*(xr-x) + cos(psi)*(yr-y)
epsi = wrap(psir-psi)
```

Let `V` be the permitted speed magnitude, `d` the travel direction (+1 forward,
−1 reverse), and `beta` the negative longitudinal correction limit fraction.
With longitudinal gain `kx`, lateral gain `ky` and damping `zeta`, the targets
before velocity and acceleration limits are

```text
Vh    = V * max(0, cos(epsi))
dv    = clamp(d*kx*ex, -beta*Vh, V-Vh)
v     = d * clamp(Vh + dv, 0, V)
kpsi  = 2*zeta*sqrt(ky)*abs(v)
omega = abs(v)*d(psir)/ds + ky*v*ey + kpsi*sin(epsi)
```

Arc length `s` increases in both directions. Yaw feedforward therefore uses
speed magnitude, while lateral feedback uses signed velocity. The lower bound
on `dv` keeps longitudinal error from cancelling all travel when `Vh > 0`.
The speed calculation uses the larger magnitude of the planned yaw gradient
and Pure Pursuit preview curvature.

During nonlinear tracking, a positive moving radius `R` caps the slew-limited
command at `abs(omega) <= abs(v)/R`. This can reduce angular speed faster than
the nominal angular deceleration limit. Validate actual braking separately.
When an accepted segment lacks explicit yaw at either end, the supplied
profile falls back to Pure Pursuit and reports the current yaw error as
`NaN`. The backend topic still identifies the selected controller.

## Progress and diagnostics

The steady-clock watchdog checks ordinary nonlinear tracking outside cusp and
goal braking regions when the speed envelope is at least 0.125 m/s. Less than
0.02 m of accepted path progress in 3 s triggers `STOPPING_FOR_TRACKING_STALL`.
After fresh odometry confirms standstill, the controller holds zero in
`TRACKING_STALL_REPLAN_REQUIRED` and requests a replacement plan using the
active plan ID. Check command arbitration and drivetrain response as well as
path geometry when diagnosing a stall.

Compare forward, reverse, curved and cusp cases under identical limits.
Record XY and signed yaw error, command saturation, measured velocity and
replan events. Run these offline checks from the repository root.

```bash
cd ros2_ws/src/autonomy/navigation_demo/src
PYTHONPATH=scripts python3 -m pytest -q \
  test/test_nonlinear_pose_tracker_without_ros.py \
  test/test_adaptive_pure_pursuit_core_circle_sim.py \
  test/test_path_yaw_diagnostics.py \
  test/test_rotation_sweep_collision.py \
  test/test_yaw_diagnostic_publishing_without_ros.py
```

The ideal unicycle tests omit skid-steer slip, actuator delays and localization
drift. They cannot establish live obstacle clearance, stopping distance or
tracking performance on the robot.
