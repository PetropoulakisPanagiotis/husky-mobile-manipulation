# Gazebo and MuJoCo calibration

[Method and interpretation](README.md) · [ICR notes](husky_calibration_icr_notes.md)

Run every command from the **repository root**. Use one simulator at a time, with the same payload, arm pose, inertial profile and surface throughout a run. Use simulator ground truth as the independent reference for every recording. Wheel odometry and wheel-aided EKF output cannot supply that reference.

## 1. Set up each terminal

```bash
# Choose the backend that was built: gazebo, mujoco or all.
source documentation/scripts/source_repos.sh --backend gazebo
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1
```

For MuJoCo, change the source command to `--backend mujoco`. If you built both simulators together, use `--backend all`. Follow the [installation guide](../installation_scripts/README.md#source-and-launch) and use the same environment in all three terminals.

## 2. Launch one simulator (Terminal 1)

The current profiles already select calibrated controller files. **For a fresh nominal calibration explicitly select `default_sim.yaml`.** To recalibrate an active controller instead, use its exact full YAML in both the launch and fitter.

```bash
D="$PWD/ros2_ws/src/mybotshop/hsky_description/urdf/config/controllers"
CFG="$D/default_sim.yaml"
```

Gazebo Fortress — `flat.sdf`, ground `mu=mu2=1.0`:

```bash
ros2 launch hsky_gazebo fortress_united.launch.py \
  world:="$PWD/ros2_ws/src/mybotshop/hsky_gazebo/worlds/flat.sdf" \
  use_wheel_slip:=false \
  x:=0.0 y:=0.0 odom_mode:=ground_truth \
  inertial_profile:=lightweight manipulator_inertial_profile:=inherit top_accessory:=basket_lid \
  use_manipulator:=true use_manipulator_control:=false use_twist_mux:=true use_rviz:=false \
  controllers_config:="$CFG"
```

MuJoCo 4 — `ground.xml`, ground sliding friction 0.6:

```bash
ros2 launch hsky_mujoco mujoco_united.launch.py \
  world:="$PWD/ros2_ws/src/mybotshop/hsky_mujoco/worlds/ground.xml" \
  x:=0.0 y:=0.0 odom_mode:=ground_truth \
  inertial_profile:=lightweight manipulator_inertial_profile:=inherit top_accessory:=basket_lid \
  use_manipulator:=true use_manipulator_control:=false use_twist_mux:=true use_rviz:=false \
  controllers_config:="$CFG"
```

Let the chassis settle. These settings match the lightweight model with a fixed arm described in the [experiment notes](husky_calibration_icr_notes.md#lightweight-navigation-baseline). The default Gazebo world is Cafe; use flat.sdf for this fit. Ground friction values are not physically equivalent between engines. Keep other command publishers and navigation off.

## 3. Record and drive (Terminals 2 and 3)

Terminal 2 — select one experiment name, using a fresh name for repeated runs:

```bash
PLATFORM=gazebo; RUN=gz_mu10_light_full_native_calib
# For MuJoCo instead: PLATFORM=mujoco; RUN=mj_mu06_light_full_native_calib
N=/husky
REF="$N/localization/odometry"
CFG="$PWD/ros2_ws/src/mybotshop/hsky_description/urdf/config/controllers/default_sim.yaml"
ros2 param dump "$N/platform_velocity_controller"
ros2 topic info "$REF" -v
ros2 topic echo "$REF" --once
ros2 topic list | grep joint_states
```

Verify all three multipliers are 1 for the nominal run. Check `child_frame_id: base_forward_link` and the GT publisher (`perfect_odom_bridge` in Gazebo; `gt_odom_to_tf` in MuJoCo). Record both joint-state topics if available, wheel odometry, GT, commands and clock:

```bash
record() {
  ros2 bag record -o "${RUN}_$1" \
    "$N/platform/joint_states" "$N/platform/dynamic_joint_states" \
    "$N/platform/odom" "$REF" "$N/platform/cmd_vel_unstamped" /clock
}
record train
```

Terminal 3 — fixed command sequences (m/s, rad/s, wall seconds). Publish through Twist Mux rather than bypassing it. Start only after the recorder is subscribed to the required topics.

```bash
drive() {
  timeout --signal=INT "${3}s" ros2 topic pub -r 30 \
    /husky/cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: $1}, angular: {z: $2}}"
  timeout --signal=INT 3s ros2 topic pub -r 30 \
    /husky/cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.0}, angular: {z: 0.0}}"
}
train_drive() {
  drive  0.20  0.0  20
  drive -0.20  0.0  20
  drive  0.0   0.4  25
  drive  0.0  -0.4  25
  drive  0.20  0.4  20
  drive  0.20 -0.4  20
}
test_drive() {
  drive  0.15  0.0  20
  drive -0.15  0.0  20
  drive  0.0   0.3  25
  drive  0.0  -0.3  25
  drive  0.15  0.3  20
  drive  0.15 -0.3  20
}
train_drive
```

Stop the recorder with Ctrl+C after the base stops. Start `record test` in Terminal 2, then `test_drive` in Terminal 3. Close the second bag after stopping the base. Both bags must use the same controller configuration. Do not reset or teleport the simulator inside a bag. Extend durations if the simulator runs slowly; the fitter uses simulation-time stamps, not wall time. Check the driving area before moving.

## 4. Fit and check (Terminal 2)

```bash
CAL=documentation/wheels_calibration/husky_calibrate.py
ros2 bag info "${RUN}_train"
ros2 bag info "${RUN}_test"
# Prefer direct joint positions with valid timestamps: SOURCE=dynamic or SOURCE=joint.
# Reconstruct from raw closed-loop wheel odometry for the matched historical experiments:
SOURCE=odom
python3 "$CAL" "$PLATFORM" "${RUN}_train" --check "${RUN}_test" \
  --config "$CFG" --source "$SOURCE" \
  --out "fit_${RUN}_spin" --write-yaml "${RUN}_trial.yaml"
python3 "$CAL" "$PLATFORM" "${RUN}_train" --check "${RUN}_test" \
  --config "$CFG" --source "$SOURCE" --turns arc \
  --out "fit_${RUN}_arc" --write-yaml "${RUN}_arc_trial.yaml"
cat "fit_${RUN}_spin/report.json"
diff -u "$CFG" "${RUN}_trial.yaml"
```

Compare spin/arc fits, held-out errors, directional bias and ICR spread. `diff` returning 1 means differences exist. Only the three absolute multipliers should change. Use `--source joint` if the regular joint topic has all four positions; if dynamic samples are missing or inconsistent at one timestamp, inspect publishers and stamps. `--source odom` is a fallback using the exact recording YAML and conventional wheel integration, not direct encoder data. Output paths must be new.

## 5. Validate the new controller online

Stop the simulator. In Terminal 1, set `RUN` to the same experiment name and set `CFG="$PWD/${RUN}_trial.yaml"`; repeat the matching launch from step 2 **without resetting CFG to the nominal file**. Verify active multipliers in Terminal 2, try a low-speed command first, then run `record after` and `test_drive` in the respective terminals. Stop the base and recorder.

```bash
python3 "$CAL" "$PLATFORM" "${RUN}_after" \
  --config "$PWD/${RUN}_trial.yaml" --source "$SOURCE" \
  --out "fit_${RUN}_after"
```

Do not apply the diagnostic refit automatically. The `training.before` errors in this report describe the active candidate, whereas the first report's `held_out.after` is an offline prediction on old wheel motion. Check actual command realization separately.

```bash
python3 - "$RUN" <<'PY'
import csv, sys
from pathlib import Path
from statistics import median
run = sys.argv[1]
for fit, bag in [(f'fit_{run}_spin', f'{run}_test'),
                 (f'fit_{run}_after', f'{run}_after')]:
    with open(Path(fit) / 'windows.csv') as f:
        rows = list(csv.DictReader(f))
    print('\n', bag, '| GT vx, vy [m/s], yaw and wheel yaw [rad/s]')
    for kind in ('forward', 'reverse', 'ccw', 'cw', 'arc_ccw', 'arc_cw'):
        q = [r for r in rows if Path(r['file']).name == bag
             and r['steady'] == '1' and r['kind'] == kind]
        if not q:
            continue
        def rate(k):
            return median(float(r[k]) / (float(r['t1_s']) - float(r['t0_s'])) for r in q)
        vx, vy, w, wo = map(rate, ('log_x_m', 'log_y_m', 'yaw_rad', 'old_yaw_rad'))
        print(f'{kind:8s} n={len(q):2d} {vx:+.4f} {vy:+.4f} {w:+.4f} {wo:+.4f}',
              f' yaw realization={100*abs(w)/0.3:.1f}%' if kind in ('ccw', 'cw', 'arc_ccw', 'arc_cw') else '')
PY
```

The displayed ratio uses the intended test command. Verify the recorded `platform/cmd_vel_unstamped` values before interpreting it as command tracking. These are maneuver medians, not time-aligned tracking RMSE. The robust ICR fit is in `report.json`; a nonzero offset remains a unicycle-model mismatch even with good yaw tracking.

For each maneuver, compare `held_out.before` in `fit_${RUN}_spin/report.json`
with `training.before` in `fit_${RUN}_after/report.json`. Inspect the number
of moving windows, speed and yaw-rate errors, and bias in both directions.
Use the same wheel source and window length in both reports.

## 6. Retain a validated calibration

The checked-in defaults are already backend-specific. Back up the current YAML before replacing it; keep `default_sim.yaml` unchanged. Only after acceptable tracking on fresh runs:

```bash
D=ros2_ws/src/mybotshop/hsky_description/urdf/config/controllers
# PLATFORM is gazebo or mujoco.
cp "$D/calibrated_${PLATFORM}.yaml" "${RUN}_previous.yaml"
cp "${RUN}_trial.yaml" "$D/calibrated_${PLATFORM}.yaml"
```

Reinstall/source the matching description package for package-URI defaults, or launch with an explicit source path. To roll back, relaunch with the previous YAML explicitly. See [current parameters and limitations](README.md#geometry).
