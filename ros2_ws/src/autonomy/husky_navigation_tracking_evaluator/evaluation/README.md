# Husky navigation tracking evaluator — offline, read-only

This offline tool analyzes ROS 2 bags from Gazebo or MuJoCo without launching any robot nodes.

## Features

- ROS 2 Humble rosbag2 reading (`sqlite3` or `mcap` when its ROS plugin is installed).
- Immutable per-`(session_id, plan_id)` evaluation windows from **`navigation_demo/msg/GlobalPlan`**, including empty-path invalidations and replans.
- Timestamped `map → base_footprint` pose reconstructed from **recorded dynamic and static TF**. It can chain `map → odom → base_footprint`; it never treats odometry position in `odom` as `map` coordinates. Missing/stale/ambiguous TF produces unavailable measurements, not a manufactured zero error.
- Controller tracking errors plus **separately labeled** progress-bounded offline projected path errors. These are not guaranteed identical to the controller's internal association.
- CSV, JSON statistics and PNG charts per plan. Controller reported success is not independent evidence of physical arrival.
- Small **local-only Flask GUI** with a sidebar tree of evaluations, upload a bag ZIP or choose a bag-directory path, asynchronous processing, and downloadable reports. Does not compare across evaluations.

## Files

```
evaluation/
├── evaluate_navigation.py      # CLI + report generation
├── bag_reader.py               # ROS bag deserialization and TF reconstruction
├── tracking_metrics.py         # Pure Python statistics + gated geometric projection
├── plot_results.py            # Save PNG plots
├── web_app.py                 # Local report browser
├── requirements-web.txt
├── tests/test_metrics.py
└── README.md
```

## Install on Ubuntu 22.04 with ROS 2 Humble

```bash
sudo apt update
sudo apt install python3-matplotlib python3-flask ros-humble-rosbag2-py
```

After [building navigation](../../navigation_demo/navigation_demo_build.md), open a fresh Bash
terminal at the repository root. Use `--backend mujoco` for a MuJoCo build.

```bash
source documentation/scripts/source_repos.sh \
  --backend gazebo \
  --with-navigation
python3 -c 'from navigation_demo.msg import GlobalPlan; import rosbag2_py; print("ROS environment OK")'
```

The ROS bag Python binding is normally supplied by `ros-humble-rosbag2-py`; verify availability for your installed Humble repositories. You also need the `navigation_demo` package built and sourced to deserialize its two custom messages. If you use MCAP, install the corresponding ROS 2 rosbag2 storage plugin. Avoid mixing pip virtualenv Python with ROS's system Python.

## Record one trial

The examples use the default namespace `husky`. For a custom simulator namespace, replace
`/husky/` in the recording command and use the recorded namespace with
`--namespace` or the **Robot namespace** field in the web app.

Start the [navigation demo](../../navigation_demo/README.md) with the controller running.
Start recording before sending a goal and keep recording through replans and
completion. Capture the `GlobalPlan`, the full map-to-base TF chain and odometry.
Check the TF topics with `ros2 topic list -t` and keep the simulator clock
monotonic throughout the trial. Use a new bag after a world reset.

```bash
ros2 bag record -o ~/rosbags/lattice_trial_01 \
  /husky/navigation/global_plan \
  /husky/navigation_controller/completion \
  /husky/navigation_controller/state \
  /husky/navigation_controller/enabled \
  /husky/navigation_controller/tracking_error \
  /husky/navigation_controller/tracking_yaw_error \
  /husky/navigation_controller/tracking_error_peak \
  /husky/navigation_controller/tracking_yaw_error_peak \
  /husky/navigation_controller/tracking_slowdown_active \
  /husky/navigation_controller/cmd_vel \
  /husky/navigation_controller/cmd_vel_collision_filtered \
  /husky/platform/cmd_vel_unstamped \
  /husky/platform_velocity_controller/cmd_vel_out \
  /husky/localization/odometry \
  /husky/platform/odom \
  /husky/navigation_controller/general_replan_request \
  /husky/navigation_controller/terminal_replan_request \
  /husky/navigation/global_plan_status \
  /husky/platform/emergency_stop \
  /husky/tf /husky/tf_static /tf /tf_static
```

Record the TF variants published by your simulator, **especially `tf_static`**. The collision-filtered command appears only in `full` mode. Some platform topics may also be absent depending on your profile. To avoid enormous bags, camera, LiDAR and pointcloud topics are intentionally excluded. `navigation/global_path` and `robot_trajectory` are convenient RViz visualizations, but not necessary for these metrics; the **identity-linked** `navigation/global_plan` is the reference.

## CLI

From the repository root in a sourced terminal, run

```bash
cd ros2_ws/src/autonomy/husky_navigation_tracking_evaluator/evaluation
python3 evaluate_navigation.py \
  --bag ~/rosbags/lattice_trial_01 \
  --output ~/husky_evaluations/lattice_trial_01 \
  --namespace husky
```

This produces `summary.json`, `plans.csv`, `samples.csv`, `events.csv`, and `plots/<session>_<plan>_{trajectory,xy_error,yaw_error,velocity,states}.png`.

To inspect a different robot frame, use `--robot-frame` with a frame in the recorded TF tree. Changing the reference point can change the measured tracking error.

## Local browser

To run the browser instead, start at the repository root in a sourced terminal.

```bash
cd ros2_ws/src/autonomy/husky_navigation_tracking_evaluator/evaluation
python3 web_app.py --port 8765
```

Open [the report browser](http://localhost:8765/) on the same computer.

The GUI has a left-side evaluation tree. Choose an **existing directory on the host running the GUI**, or upload a `.zip` created from the ROS bag directory (contains `metadata.yaml` plus the bag storage files):

```bash
cd ~/rosbags
zip -r lattice_trial_01.zip lattice_trial_01/
```

The app has no authentication. Keep the loopback-only binding in `web_app.py`. The web app stores reports at `~/husky_evaluations/<timestamp>_<label>_<id>/`; uploaded bags are extracted at `~/husky_evaluations/_uploads/` and remain there until you delete them. The CLI can use any output directory. For a very large bag, local folder selection avoids ZIP upload and storage duplication. Submitted jobs run in a background thread and are reported as `INTERRUPTED` if the web server restarts mid-evaluation.

## Metric definitions, limitations and checks

The evaluator uses `navigation_controller/` for both controller backends.
For older bags it falls back to `adaptive_pure_pursuit/` if no supported
`navigation_controller/` topic is present for the selected robot. It never
combines the two streams. Existing `app_*` and `cmd_app_*` report fields
refer to the selected controller. In the simulator profiles, these command
streams are relative to the robot namespace.

| Field prefix | Topic | Meaning |
| --- | --- | --- |
| `cmd_safety` | `navigation_controller/cmd_vel_collision_filtered` | Collision Monitor output before the limiter, in `full` mode |
| `cmd_app` | `navigation_controller/cmd_vel` | Final navigation command sent to Twist Mux |
| `cmd_mux` | `platform/cmd_vel_unstamped` | Twist Mux output, which may come from another source |
| `cmd_platform` | `platform_velocity_controller/cmd_vel_out` | Platform controller output if published |

The separate `cmd_vel` and `safety/cmd_vel` topics are Twist Mux inputs.
Bags that only recorded those inputs cannot provide the corresponding output traces.

- `samples.csv`: one row per available odometry timestamp; pose and projection fields are **blank if unavailable**. `state`, command outputs, and controller metrics are joined using previous samples only, with a bounded age for numeric telemetry. Plot times are seconds since the recorder received the corresponding GlobalPlan. They follow bag receive time, which can differ from simulated elapsed time. Pose lookup uses the odometry header stamp when positive.
- `plans.csv`: one row per accepted plan generation; statistics in `app_xy_tracking_m_*` and `app_abs_yaw_tracking_deg_*` come from the **raw recorded controller error topics** (not lower-rate odometry resampling), during `TRACKING_FORWARD` / `TRACKING_REVERSE` states. Separate all-state metrics and `app_peak_yaw_reported_deg` retain high peaks during alignment. `app_max_current_yaw_state` identifies which state produced the largest finite raw yaw-error observation.
- `offline_xy_tracking_m_*` and `offline_abs_yaw_tracking_deg_*` use a **separate progress-bounded projection** on the accepted plan, which can differ from the controller’s projection gate. It intentionally abstains when association is ambiguous or too far away. A* paths missing explicit yaw cannot yield offline yaw error.
- `estimated_travel_m` is the observed XY distance of the TF-estimated robot track, summed only across valid consecutive samples at most 0.5 s apart. It may **underestimate** distance when samples are missing or the robot moves between samples.
- `tracking_time_observed_s` counts measured time intervals in `TRACKING_*` states with finite XY error, excluding telemetry gaps >0.5 s. Duration above limits uses sample-held values and omits such gaps.
- The velocity plot compares commands with `localization/odometry` in m/s and rad/s, using `platform/odom` if localization odometry is missing. Command timestamps use bag receive time. The comparison cannot isolate actuator delay or torque response. Missing optional topics produce gaps or absent lines.
- TF samples interpolate between recorded transforms only within a bounded per-edge age (`--tf-max-age`, default 0.35 s). Missing, conflicted, out-of-date or future-only edges are rejected. This yields measured-coverage gaps rather than false certainty. If the robot uses low-rate global localization, increase the age only after measuring its update period and uncertainty.
- A recorded `ControllerCompletion.goal_reached=true` is **controller-reported completion**. It is not independent proof of successful transport, localization accuracy, payload delivery, or safe obstacle clearance. This evaluator does not output PASS on that evidence alone.
- Bags that omit `/tf_static` or the full pose chain can still produce controller error/velocity plots, but cannot produce an independent map-frame actual path. Zero data do not mean zero error.
- This tool has **no ROS outputs** and does not authorize operation based on evaluation scores.

## Verify

Run these offline tests from the repository root.

```bash
cd ros2_ws/src/autonomy/husky_navigation_tracking_evaluator/evaluation
python3 -m unittest discover -s tests -v
python3 -m py_compile *.py
```

Tests cover metric math, plan invalidations/replans, past-only time joins, TF composition/interpolation/freshness and synthetic evaluator inputs. Check `rosbag2_py` separately with a recorded trial from your simulator. Compare controller and offline metrics manually. Use repeated trials with matched routes, speeds and payloads to compare A* and state lattice planning.
