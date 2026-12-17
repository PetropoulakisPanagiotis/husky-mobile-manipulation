# Husky wheel odometry calibration in simulation

**ROS 2 Humble · Gazebo Fortress · MuJoCo 4**

Use one offline fitter to answer three questions. How far does the base travel per wheel revolution? How far does it turn for a given difference in wheel travel? Where does the chassis pivot during a spin?

| Start here | What you will find |
|---|---|
| **[Gazebo and MuJoCo](README_simulations.md)** | Launch either simulator, record ground truth, fit separate controller files and test them. |
| **[Calibration and ICR notes](husky_calibration_icr_notes.md)** | Measured MuJoCo results, model mismatch and proposed odometry/MPPI extensions |
| **[Calibration script](husky_calibrate.py)** | Python tool for ROS 2 bags or synchronized CSV data. It never commands motion, broadcasts TF or overwrites an existing controller file. |

[Try the example](#try-the-example) · [Plan a run](#plan-a-run) · [Geometry](#geometry) · [Maths](#maths) · [Turning center](#turning-center) · [Check the result](#check-the-result) · [Troubleshooting](#troubleshooting)

## Folder setup

Run from the **repository root**. For a simulator run, source the matching workspace as shown in the [simulation guide](README_simulations.md). For bags, use the matching ROS messages, storage plugin, NumPy and PyYAML.

```bash
python3 -c 'import numpy, yaml, rosbag2_py, rclpy, rosidl_runtime_py, control_msgs, nav_msgs'
```

The synthetic CSV example checks the fitter without ROS. Simulator calibration depends on the active controller, reference and robot configuration.

## Try the example

Python 3 and NumPy are enough for this section. Run from the repository root. The built-in test works even without the example CSVs.

```bash
CAL=documentation/wheels_calibration/husky_calibrate.py
python3 "$CAL" demo
python3 "$CAL" --help
```

The bundled [training data](example_train.csv) and [test data](example_check.csv) describe two different synthetic routes with small amounts of pose noise. Here `mujoco` labels the report. Without `--config`, the fitter assumes the same nominal geometry and unit multipliers for either simulator.

```bash
python3 "$CAL" mujoco documentation/wheels_calibration/example_train.csv \
  --check documentation/wheels_calibration/example_check.csv --out practice_fit
```

Compare `practice_fit/report.json` with these values. Choose a new output directory if you repeat the command.

| Quantity | Used to generate the example | Recovered from the example |
|---|---:|---:|
| Effective radius on each side | 0.1600 m | 0.1600 m |
| Effective track width | 1.0800 m | 1.0801 m |
| Spin center, forward | +0.1000 m | +0.0998 m |
| Spin center, left | +0.0100 m | +0.0099 m |

The test route's yaw-rate root mean square error (RMSE) fell from about 7.50°/s to 0.038°/s. This checks the calculation on known data. Use the example multipliers only for this synthetic dataset.

## Plan a run

Use one surface and configuration per fit. Keep arm pose, payload, contact settings and controller parameters consistent. Record the world or floor, speed and chosen YAML. Use the same ROS domain in all terminals for one experiment. Use a separate domain for other experiments.

### Choose the measurement

The default namespace in both simulators is `/husky`. Wheel feedback supplies the input. A second measurement of chassis motion supplies the reference.

| Signal | ROS topic under the namespace | Use |
|---|---|---|
| Wheel joint positions | `platform/dynamic_joint_states` or `platform/joint_states` | Preferred input (`--source dynamic` or `joint`). Check all four positions in radians and valid timestamps. |
| Selected velocity command | `platform/cmd_vel_unstamped` | Compare command realization; not an encoder measurement. |
| Wheel odometry | `platform/odom` | Baseline or fallback input with the recording's original YAML. |
| Simulation physics pose | `localization/odometry` | Valid for this procedure with `odom_mode:=ground_truth`. |

Use **measured positions**. Commands such as `cmd_vel` describe requested motion and can differ from wheel feedback because of limits, actuator dynamics and slip.

### Drive the training and test routes

Record a few stationary seconds before and after each run. Keep the floor, payload, arm pose, controller parameters and contact settings consistent. Note the world, speed and surface in the run log.

| Training maneuver | Suggested collection | What it identifies |
|---|---|---|
| Forward and reverse | Several passes of 3–5 m where clear, with steady speed | Distance scale and directional bias |
| Clockwise and counterclockwise spins | Several steady seconds each way, ideally repeated up to a full turn where appropriate | Yaw gain and signed pivot |
| Left and right arcs | Two different radii in both directions | How well spin calibration predicts driving turns |
| Pauses | 2–3 seconds between maneuvers | Settling and timing checks |

Use the fixed straight, spin and arc sequences in the [simulation guide](README_simulations.md#3-record-and-drive-terminals-2-and-3). Record **another bag** for validation at distinct speeds. Keep the original YAML active for both bags. Avoid teleports, time resets and SLAM relocalizations during a bag. Stop the base, then stop the recorder with Ctrl+C before starting the next bag.

The default fit needs at least three steady windows **in each of four directions**. Cover at least 0.30 m each way on the straights and at least 0.35 rad each way on the spins. These are minimum checks. For repeatability, collect longer runs.

## Geometry

The robot model specifies the nominal wheel radius. A straight run gives its effective rolling radius. If the wheels turn once and the chassis travels 1.00 m, the effective radius for that run is $1.00/(2\pi) \approx 0.1592$ m. You can measure that value even when the modeled tire radius is 0.1651 m.

**Nominal** means the dimension specified in the model. **Effective** means the value that makes a simple wheel model reproduce the measured motion. Skid, contact parameters, surface and load can change the fitted values. The effective track can be much wider than the chassis.

| Quantity | Symbol | Value or interpretation |
|---|---|---|
| Nominal wheel radius | $r_0$ | 0.1651 m |
| Nominal track | $b_0$ | 0.555 m across the left and right wheel centerlines |
| Wheelbase | $L$ | 0.512 m between front and rear axles. Do not use this as the track. |
| Effective radii | $r_L,r_R$ | Meters of rolling distance per radian of wheel rotation |
| Effective track | $b$ | Difference in side travel per radian of chassis yaw |
| Spin center | $(c_x,c_y)$ | Signed location of the pivot in the forward base frame, in meters |

The [ROS 2 drive controller][controller] applies three dimensionless multipliers in the `platform_velocity_controller` block. The current checked-in profiles select the following controller files:

| Platform and profile | Controller file | Radius scales L / R | Track scale | Effective radius / track |
|---|---|---:|---:|---:|
| [Gazebo][gzprofile] | [calibrated_gazebo.yaml][gzcfg] | 1.000000 / 1.000000 | 1.598252 | 0.16510 / 0.88703 m |
| [MuJoCo][mjprofile] | [calibrated_mujoco.yaml][mjcfg] | 0.999870 / 0.999870 | 3.193315 | 0.16508 / 1.77229 m |

For nominal simulator calibration, explicitly select [default_sim.yaml][simcfg] (all multipliers 1.0). The simulator defaults are already calibrated; **never use the nominal YAML to invert a calibrated bag**.

The [experiment notes](husky_calibration_icr_notes.md#lightweight-navigation-baseline) report results for complete lightweight robots with frozen manipulators, basket lids and native contacts. Gazebo used `flat.sdf` (`mu=mu2=1.0`); MuJoCo used `ground.xml` (sliding friction 0.6). Held-out offline yaw-rate RMSE fell from 5.252 to 1.255 deg/s and from 7.585 to 0.936 deg/s, respectively. Fresh online command tracking remains to be validated. These estimates depend on the simulated configuration. Friction settings are specific to each engine.

For example, one wheel revolution corresponds to $2\pi(0.1651)=1.0374$ m with nominal geometry. Compare this with the simulated ground-truth displacement over a steady straight run.

### The correct frame and wheel signs

Use `base_forward_link` as the base frame $B$. Its origin is halfway between the axles, with positive $x$ forward, positive $y$ left and positive yaw counterclockwise. The [platform model][model] puts `base_link` at the same origin with a 180° yaw rotation. The controller's side assignments are intentional.

| Controller side | Joint names averaged by the fitter |
|---|---|
| Left | `front_right_wheel_joint` and `rear_right_wheel_joint` |
| Right | `front_left_wheel_joint` and `rear_left_wheel_joint` |

Spatial FL/FR/RL/RR in `base_forward_link` correspond to original `rear_right`, `rear_left`, `front_right`, `front_left` joint prefixes, respectively. Both side angles should increase in forward motion. A positive spin should give more travel on the controller's right side. Check joint groups, axes and the reference child frame if either sign is wrong.

## Maths

### 1. From wheel angles to motion

Use meters, seconds and radians. In one short interval call the controller-side wheel angle increments $q_L$ and $q_R$. Average the two front/rear increments on each side. Let $m_L,m_R,m_b$ denote the three YAML multipliers.

$$
r_L=r_0m_L,\qquad r_R=r_0m_R,\qquad b=b_0m_b
$$

The wheel travel is $s_L=r_Lq_L$ and $s_R=r_Rq_R$. The [odometry code][odomcode] predicts a forward increment and a yaw increment.

$$
\widehat X=\frac{s_L+s_R}{2},\qquad
\widehat\theta=\frac{s_R-s_L}{b}
$$

The same parameters convert a requested forward speed $v$ and yaw rate $\omega$ to wheel speeds.

$$
\dot\phi_L=\frac{v-b\omega/2}{r_L},\qquad
\dot\phi_R=\frac{v+b\omega/2}{r_R}
$$

A larger track reduces the predicted yaw for recorded wheel motion. It also makes the controller command a larger wheel-speed difference for a future turn. That is why a good offline fit still needs a fresh drive.

### 2. Measure the same motion from the reference

Use the pose of $B$ at the same two timestamps in one continuous world frame. Given positions $p_0,p_1$ and unwrapped headings $\psi_0,\psi_1$, define $\theta=\psi_1-\psi_0$ and let $R(\alpha)$ be a planar rotation. The fitter uses the planar rigid-motion logarithm.

$$
\begin{bmatrix}X\\Y\end{bmatrix} =
\frac{R(-\psi_0-\theta/2)(p_1-p_0)}
{\operatorname{sinc}(\theta/2)},
\qquad \operatorname{sinc}(z)=\frac{\sin z}{z}
$$

At zero use $\operatorname{sinc}(0)=1$. This removes a constant world origin and heading difference and accounts for the chord of a turn. On a steady interval, $X$ and $Y$ equal forward and lateral body velocities multiplied by elapsed time. A discontinuous map correction still corrupts the interval.

The default estimator interpolates using message header stamps, unwraps yaw and uses non-overlapping 1 s windows. It excludes gaps over 0.25 s and large jumps. It compares wheel increments in the two halves of each window to select steady motion. Robust regression through the origin downweights unusually large residuals.

#### When an old bag contains only wheel odometry and a reference

Use `--source odom` with the YAML from that run. The fitter first computes the forward and yaw increments $X_w,\theta_w$ from consecutive `platform/odom` poses. It reverses the controller calculation with the old effective dimensions.

$$
q_L \approx \frac{X_w-b_{\mathrm{old}}\theta_w/2}{r_{L,\mathrm{old}}},\qquad
q_R \approx \frac{X_w+b_{\mathrm{old}}\theta_w/2}{r_{R,\mathrm{old}}}
$$

This approximation works best at high sample rates. Use raw, closed-loop wheel odometry. An EKF or a SLAM trajectory can contain corrections that the controller never integrated. The independent reference still supplies the actual base motion.

### 3. Estimate radius first, then track

The default assumes equal effective radii $r_L=r_R=r$. Define the mean and half-difference of the wheel angle increments.

$$
s=\frac{q_R+q_L}{2},\qquad h=\frac{q_R-q_L}{2}
$$

1. Fit $X\approx r s$ on forward and reverse runs. The slope gives the effective radius.
2. Fit $\theta\approx g h$ on clockwise and counterclockwise spins. Since $g=2r/b$, compute $b=2r/g$.
3. Divide by the nominal values to get the three absolute controller multipliers.

$$
m_L=\frac{r_L}{r_0},\qquad m_R=\frac{r_R}{r_0},\qquad m_b=\frac{b}{b_0}
$$

**Worked example.** Suppose each wheel turns 10 rad while the base travels 1.60 m straight. Then $r=1.60/10=0.160$ m. In a separate spin, $q_L=-3.375$ rad, $q_R=+3.375$ rad and measured yaw is $+1.00$ rad. Thus $b=0.160(3.375+3.375)/1.00=1.080$ m. The resulting ideal scales are about 0.96911 on each wheel and 1.94595 for track. These are illustrative values.

Use `--split-radii` only when repeated straight runs show consistent steering bias. It estimates $\epsilon=k_s/k_h$ from $\theta\approx k_h h+k_s s$, then fits $X\approx \bar r(s+\epsilon h)$ and $\theta\approx g(h+\epsilon s)$. The radii become $\bar r(1-\epsilon)$ and $\bar r(1+\epsilon)$. Uneven traction or a sloping floor can mimic this effect.

### 4. Check by hand with floor marks

For equal original radii, compare measured straight distance $D_{\mathrm{ref}}$ with wheel distance $D_w$. Compare signed cumulative yaw $\Theta_{\mathrm{ref}}$ with wheel yaw $\Theta_w$ for a separate turn. If both runs used the **same old configuration**, then

$$
k_D=\frac{D_{\mathrm{ref}}}{D_w},\qquad
m_{r,\mathrm{new}}=m_{r,\mathrm{old}}k_D,\qquad
m_{b,\mathrm{new}}=m_{b,\mathrm{old}}k_D\frac{\Theta_w}{\Theta_{\mathrm{ref}}}
$$

For 2.00 m measured versus 2.04 m from the wheels and 360° measured versus 400° from the wheels, the factors are 0.9804 for radius and 1.0893 for track. If you already changed the radius and recorded a new spin, apply just the yaw ratio to that recording's track multiplier. Sum unwrapped incremental yaw across a revolution. The starting and ending orientations alone can be identical.

## Turning center

During a steady spin about $C$, the pivot has zero velocity. At the base origin this gives $v_x=\omega c_y$ and $v_y=-\omega c_x$. In terms of the measured body increments,

$$
c_x=-\frac{Y}{\theta},\qquad c_y=\frac{X}{\theta}
$$

For example, $Y=-0.025$ m during a $+0.25$ rad turn gives $c_x=+0.10$ m, ten centimeters forward. The script fits slopes over steady spins, separately by direction and together. It discards nearly straight intervals for this calculation. A full-turn endpoint can conceal the pivot because the base can return to its start.

For a geometric example, suppose the chassis turns 52° and its midpoint moves 0.143 m. If the pivot stays fixed, its distance from the midpoint is

$$
\lVert c\rVert=\frac{0.143}{2\sin(52^\circ/2)}\approx0.163\ \mathrm{m}.
$$

![Chassis axes and a 52° turn with a 14.3 cm chord and 16.3 cm pivot distance](turning_center.png)

The chord gives only the magnitude. Use the signed trajectory to identify the direction. **Keep the base TF fixed.** A repeatable forward pivot could motivate an estimator with $v_y=-c_x\omega$. The standard differential-drive controller assumes zero lateral velocity and has no pivot multiplier.

In a historical MuJoCo run with the `physical` inertial profile, the [instantaneous center of rotation (ICR)](husky_calibration_icr_notes.md) was **12.66 cm forward and 2.08 cm left** of the base origin. Gazebo B yielded a robust forward ICR fit of 12.73 cm (training) and 11.93 cm (held-out), with 7.22 cm held-out MAD. For that simulated configuration only, a provisional $d_x=0.13$ m can be tested in MPPI via $v_y=-d_x\omega$ using achieved angular velocity; this is not a fixed simulator parameter or a validated constant on all terrains. Calibration changes both wheel commands and the wheel estimate, but does not remove physical lateral motion. The revised lightweight frozen model instead yielded training offsets of -3.85 mm (Gazebo) and about +0.5 mm (MuJoCo); this was observed before applying the new multipliers.

### Separate four effects

| Observation | Check |
|---|---|
| Paths start at different XY or heading | A fixed world transform cancels in relative increments. Verify that both describe the same physical base point. |
| A sensor or marker traces an arc | Convert its measured pose using $T_{WB}=T_{WS}(T_{BS})^{-1}$. A known 25 cm forward marker aligned with the base uses `--ref-child marker --base-to-ref 0.25 0 0`. Do this once. Transform tilted sensors in 3D first. |
| Turns appear delayed | `--scan-lag` compares yaw rates over ±0.5 s. A broad peak or skid response can mimic lag. `--ref-shift -0.08` subtracts 80 ms from reference stamps only if independently justified. |
| The corrected midpoint still moves in spins | Compare signed centers and their spread across directions, speeds and surfaces. A moving center is a property of the observed motion. |

## Check the result

The script writes new files when requested. Give every experiment fresh output names. A trial YAML remains inactive until selected in a launch.

| Output | How to read it |
|---|---|
| `report.json` → `candidate` and `effective_m` | Absolute multiplier values and lengths in meters. Replace the old multipliers once. |
| `fit.steady_windows` and `fit.warnings` | Verify adequate motion in each direction and investigate missing data or unusual changes. |
| `fit.width_by_maneuver_m` | Compare spins and arcs. If arcs dominate normal use, also try `--turns arc` with both directions and test on another route. |
| `fit.spin_center` and `held_out.spin_center` | Compare `cw`, `ccw` and `both`. MAD is median absolute deviation across windows. A null center means insufficient turning evidence. |
| `held_out.before` and `held_out.after` | Compare forward RMSE in m/s and yaw-rate RMSE in degrees/s for each maneuver. Check bias and lateral residuals too. |
| `windows.csv` | Inspect each accepted interval's wheel angles, reference increments, class, steadiness flag and old/new predictions. |
| `*_trial.yaml` | A full controller file with three multiplier values replaced. Inspect it with `diff -u`. |

**Adopt a candidate only after a new test drive.** Look for lower errors on representative turns and straights, stable results across repetitions and no unacceptable regression in either direction. A global average can hide a poor clockwise turn. Report the pivot as unresolved if its sign varies or the estimated offset is small relative to spread.

### What changes in the repository

The launch profiles select `controllers_config` from `ros2_ws/src/mybotshop/hsky_description/urdf/config/controllers/`. Test an absolute trial path first. Both simulator profiles already select their backend-specific calibrated YAMLs. After validation, replace the matching file with a reviewed candidate and reinstall/source the affected packages; retain a rollback copy.

| Profile under `ros2_ws/src/mybotshop/` | Controller YAML |
|---|---|
| [`hsky_gazebo/config/profiles/default_sim.yaml`][gzprofile] | `package://hsky_description/urdf/config/controllers/calibrated_gazebo.yaml` |
| [`hsky_mujoco/config/profiles/default_sim.yaml`][mjprofile] | `package://hsky_description/urdf/config/controllers/calibrated_mujoco.yaml` |

Keep joint polarity, nominal URDF geometry, speed limits and the TF tree unchanged for this calibration. Keep one owner of `odom` to `base_forward_link`. Treat contact physics and EKF tuning as separate experiments.

### Check the trial on a new recording

Use the [online validation procedure](README_simulations.md#5-validate-the-new-controller-online)
to repeat the test route with the candidate YAML. Compare `held_out.before` in
the original report with `training.before` in the fresh report. Both use the
controller parameters active during their respective recordings. Inspect
forward and yaw-rate errors separately for each direction and maneuver.
Compare cumulative yaw on each spin using unwrapped increments in `windows.csv`.
A full turn can disappear in the difference between wrapped endpoint headings.

## Troubleshooting

| Symptom | Action |
|---|---|
| All wheel and reference measurements agree exactly | Check `odom_mode:=ground_truth` and the reference publisher. MuJoCo wheel mode passes wheel odometry through. |
| Repeated inconsistent wheel timestamps | Inspect publishers, header stamps and clock resets. Do not silently deduplicate conflicting samples. Use valid regular joint positions or raw wheel odometry with the exact recording YAML. |
| Missing wheel positions | Run `ros2 bag info BAG`. Use `--source joint` only if all four wheel positions exist on `platform/joint_states`. For a remap add `--wheels /absolute/topic`. |
| Old bag has only wheel odometry and a separate pose | Supply `--source odom --config used.yaml`. It approximates wheel angles by inverting short controller pose increments using the old effective radii and track. |
| Only wheel measurements are available | Absolute scale needs a metric reference. A corrected gyro can check yaw, but cannot determine travel distance or pivot location alone. |
| Missing frame, jumps or empty overlap | Verify measurement stamps, parent and child frames and sensor extrinsics. Split recordings at clock resets or map jumps. Use `--ref-child base_forward_link` for a stamped pose already expressed at that point. |
| Too little steady motion | Collect longer legs in both directions. Default windows are 1 s. `--window 0.5` can help short steady legs if the pose source is fast enough. |
| Different robot namespace | Use `--ns` and specify the actual absolute reference topic with `--ref`. |
| Output already exists | Choose new values for `--out` and `--write-yaml`. Keep the original result for comparison. |

**CSV input.** Use the exact header `t_s,left_rad,right_rad,x_m,y_m,yaw_rad`. Each row contains aligned time, cumulative controller-side mean angles and the pose of `base_forward_link` in a fixed frame. Apply extrinsics and clock correction before exporting. Omit the ROS topic and frame options for CSV.

[controller]: ../../ros2_ws/src/third_party/ros2_controllers_humble/diff_drive_controller/src/diff_drive_controller.cpp
[odomcode]: ../../ros2_ws/src/third_party/ros2_controllers_humble/diff_drive_controller/src/odometry.cpp
[model]: ../../ros2_ws/src/mybotshop/hsky_description/urdf/model/10_platform_assembly.xacro
[simcfg]: ../../ros2_ws/src/mybotshop/hsky_description/urdf/config/controllers/default_sim.yaml
[gzcfg]: ../../ros2_ws/src/mybotshop/hsky_description/urdf/config/controllers/calibrated_gazebo.yaml
[mjcfg]: ../../ros2_ws/src/mybotshop/hsky_description/urdf/config/controllers/calibrated_mujoco.yaml
[gzprofile]: ../../ros2_ws/src/mybotshop/hsky_gazebo/config/profiles/default_sim.yaml
[mjprofile]: ../../ros2_ws/src/mybotshop/hsky_mujoco/config/profiles/default_sim.yaml
