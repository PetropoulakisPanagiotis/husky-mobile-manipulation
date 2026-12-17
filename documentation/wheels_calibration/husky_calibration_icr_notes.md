# Husky simulation calibration and the instantaneous center of rotation

[Main calibration guide](README.md) · [Turning-center formulation](README.md#turning-center) · [Simulation procedure](README_simulations.md)

The measurements below come from earlier Gazebo and MuJoCo experiment notes.
The bundled CSVs contain synthetic practice data. They cannot reproduce those
simulation measurements. In this guide, `physical` and `lightweight` refer
to simulator inertial profiles.

In a MuJoCo test with the `physical` profile, the calibrated Husky turned at nearly the requested rate, but its midpoint still traced an arc. In the fresh MuJoCo trial, the fitted instantaneous center of rotation (ICR) was **12.66 cm forward and 2.08 cm left** of `base_forward_link`. Yaw-rate error fell even as lateral speed increased. The standard wheel model still assumes zero sideways velocity.

Keep the base frame and wheel assignments fixed. Use **0.13 m forward** only as a hypothesis for the historical `physical` configuration. The odometry and MPPI extensions below are proposals.

[Lightweight baseline](#lightweight-navigation-baseline) · [Historical measurements](#mujoco-results) · [Controller maths](#wheel-commands-and-odometry) · [ICR maths](#where-the-husky-turns) · [Odometry proposal](#proposed-wheel-odometry-extension) · [MPPI](#proposed-mppi-models) · [Wheel mapping](#frame-and-wheel-mapping) · [Checklist](#validation-checklist) · [Source files](#repository-references)

## Lightweight navigation baseline

Subsequent flat-ground tests used the `lightweight` model with unchanged chassis and wheel inertials. Accessory inertials were scaled by `1e-4`. The arm and gripper were fixed in the navigation pose with a basket, divider and lid. These runs used independent ground truth, nominal wheel multipliers and native contacts (`use_wheel_slip:=false` for Gazebo). Both simulator launch profiles now select the lightweight model and **calibrated** multipliers by default. To reproduce the nominal setup, [select the nominal controller file explicitly](README_simulations.md#2-launch-one-simulator-terminal-1). Gazebo used `flat.sdf` with ground `mu=mu2=1.0`; MuJoCo used `ground.xml` with sliding friction 0.6. Geometry and sensor frames were retained.

| Spin-fit metric | Gazebo complete lightweight | MuJoCo complete lightweight |
|---|---:|---:|
| Training longitudinal ICR (mm) | -3.85 | +0.5 (rounded) |
| Training lateral ICR (mm) | +0.01 | -0.5 (rounded) |
| Training longitudinal ICR MAD (mm) | 1.86 | 3.3 |
| Held-out longitudinal ICR (mm) | -3.95 | Not reported |
| Held-out yaw-rate RMSE, nominal -> offline candidate (deg/s) | 5.25186 -> 1.25467 | 7.58533 -> 0.93626 |
| Held-out longitudinal RMSE (m/s) | 0.00406 | 0.00074 |
| Separation multiplier | 1.59825218 | 3.19331496 |
| Both radius multipliers | 1.0 | 0.99986989 |

Runs: `gz_mu10_light_full_native` and `mj_mu06_light_full_native` (`_train`, `_test`, `--source odom` with the nominal YAML). The lightweight arm-free Gazebo run yielded -4.76 mm training and -4.80 mm held-out longitudinal ICR. Compared with the earlier training offsets under the `physical` profile (+127.29 mm Gazebo, +139.06 mm MuJoCo), the revised configuration nearly eliminated the persistent longitudinal displacement in these tests. This is not proof of a zero ICR, a single causal mechanism, or physical realism: inertials, arm state, accessory geometry and (Gazebo) WheelSlip changed. MAD describes within-run window spread, not repeatability across independent runs. Wheel-to-body yaw attenuation remains substantial; the new multipliers are offline candidates already checked into the backend-specific YAMLs, pending fresh online validation. Avoid compensating twice in MPPI. Use the `physical` simulator profile to study how payload and center of mass affect ICR.

## MuJoCo results

The remaining measurements in this section use the historical MuJoCo `physical` inertial profile.

### Provisional setup

The four-wheel skid-steer model carries an xArm6 and payload. The experiment used `odom_mode:=ground_truth` to measure the motion of `base_forward_link` independently of the wheel estimate.

| Contact setting | Ground | Tires |
|---|---|---|
| Friction vector | `0.6 0.03 0.001` | `1 0.005 0.0001` |
| Contact dimension (`condim`) | 3 | 3 |
| Priority | 1 | 0 |

With `condim=3`, sliding friction acts in both tangential directions. Torsional and rolling friction are inactive. For dynamically combined contacts, the higher-priority ground geometry is intended to determine the wheel–ground friction. Check the loaded scene and contacts after changing worlds.

The provisional isotropic coefficient $\mu=0.6$ belongs to this experiment. Choosing friction solely to force a desired separation or yaw response would confound the physics and the calibration.

| Wheel model | Nominal | Multiplier | Effective |
|---|---:|---:|---:|
| Left radius | 0.1651 m | 0.9999088891 | 0.165085 m |
| Right radius | 0.1651 m | 0.9999088891 | 0.165085 m |
| Track width | 0.555 m | 2.7187030426 | 1.508880 m |

The trial file was `mj_mu06_odom_trial.yaml`. The 1.508880 m effective track converts wheel travel differences into yaw. The physical track stays at 0.555 m. See [nominal and effective dimensions](README.md#geometry).

### Does the friction setting explain the result?

Both runs used the same prescribed commands and reconstructed wheel motion from wheel odometry.

| Metric | $\mu=0.6$ | $\mu=0.4$ |
|---|---:|---:|
| Separation multiplier from spins | 2.718703 | 2.718347 |
| Separation multiplier from arcs | 2.715430 | 2.714673 |
| Effective track (m) | 1.508880 | 1.508682 |
| Fitted angular factor | 0.3678 | 0.3678 |
| Fitted forward ICR (m) | 0.1391 | 0.1378 |
| Held-out yaw-rate RMSE, offline refit (°/s) | 0.3562 | 0.3460 |

The two fits were close at these commands. Isotropic scaling can change both longitudinal and lateral force limits. Acceleration, slopes, contact saturation or a different load distribution could expose larger differences.

Earlier $\mu=1.0$ runs used different angular speeds and direct joint feedback. A matched comparison is still missing. These results alone give little reason to switch to anisotropic friction.

### Fresh drive with the calibrated controller

The median input commands matched across runs on `platform/cmd_vel_unstamped` under the simulator namespace. Ground truth (GT) here means the simulator's measurement of chassis motion. The values below are medians over steady maneuvers. They do not measure sample-by-sample tracking.

| Maneuver | Command | GT with nominal controller | GT with calibrated controller |
|---|---:|---:|---:|
| Forward $v_x$ (m/s) | +0.15 | +0.1500 | +0.1500 |
| Reverse $v_x$ (m/s) | −0.15 | −0.1500 | −0.1500 |
| Counterclockwise spin $\omega$ (rad/s) | +0.30 | +0.0779 | +0.3058 |
| Clockwise spin $\omega$ (rad/s) | −0.30 | −0.0756 | −0.3136 |
| Left arc $\omega$ (rad/s) | +0.30 | +0.0786 | +0.3125 |
| Right arc $\omega$ (rad/s) | −0.30 | −0.0786 | −0.3075 |

Across the four turning medians, mean achieved yaw-rate magnitude divided by 0.30 rad/s rose from **25.89% to 103.28%**. Mean absolute relative error fell from **74.11% to 3.28%**. The calibrated base slightly exceeded the requested turn rate.

### How accurately did the wheels predict the chassis motion?

These numbers compare wheel odometry with GT on **fresh pre- and post-calibration bags** over moving windows.

| Metric | Nominal | Calibrated |
|---|---:|---:|
| Yaw-rate root mean square error (°/s) | 6.56345 | 2.18488 |
| Forward velocity $v_x$ root mean square error (m/s) | 0.00191 | 0.00788 |
| Unmodeled lateral velocity $v_y$ root mean square (m/s) | 0.00921 | 0.03427 |

Yaw prediction improved. Forward error and unmodeled sideways motion grew. Faster actual turning increases lateral speed when the pivot stays ahead of the base.

**Keep the two tests separate.** The 0.3562°/s result came from an offline refit on recorded data. The fresh drive produced 2.18488°/s (about 2.185°/s) after the new controller parameters changed the wheel motion.

## Wheel commands and odometry

The vendored `diff_drive_controller` uses effective radius $r$ and effective track $b$ in both directions. Here the radii are equal. Each measured side speed averages two wheel joints in the [controller's driving frame](#frame-and-wheel-mapping).

**From a chassis command to wheel rates**

$$
\dot q_{L,\mathrm{cmd}}=\frac{v_{\mathrm{cmd}}-b\omega_{\mathrm{cmd}}/2}{r},
\qquad
\dot q_{R,\mathrm{cmd}}=\frac{v_{\mathrm{cmd}}+b\omega_{\mathrm{cmd}}/2}{r}
$$

**From measured wheel rates to the wheel estimate**

$$
v_{x,\mathrm{odom}}=\frac{r}{2}(\dot q_{R,\mathrm{meas}}+\dot q_{L,\mathrm{meas}}),
\qquad
\omega_{\mathrm{odom}}=\frac{r}{b}(\dot q_{R,\mathrm{meas}}-\dot q_{L,\mathrm{meas}})
$$

A larger $b$ requests a larger wheel-speed difference for a given yaw command. For the same recorded wheel-speed difference, it predicts less yaw. The nominal simulation uses `open_loop: false`, so wheel feedback drives odometry. Changing $b$ provides feedforward compensation. Closing a feedback loop on actual chassis velocity would require a separate measurement.

### Three ways to compare yaw rates

For nonzero denominators and aligned measurements,

$$
\frac{\omega_{\mathrm{GT}}}{\omega_{\mathrm{cmd}}} =
\frac{\omega_{\mathrm{GT}}}{\omega_{\mathrm{odom}}}
\cdot
\frac{\omega_{\mathrm{odom}}}{\omega_{\mathrm{cmd}}}.
$$

The counterclockwise spin provides a useful example.

| Quantity | Nominal | Calibrated |
|---|---:|---:|
| Requested yaw rate $\omega_{\mathrm{cmd}}$ (rad/s) | 0.3000 | 0.3000 |
| Wheel estimate $\omega_{\mathrm{odom}}$ (rad/s) | 0.2184 | 0.2692 |
| Chassis yaw rate $\omega_{\mathrm{GT}}$ (rad/s) | 0.0779 | 0.3058 |
| Chassis / command | 0.2597 | 1.0193 |
| Chassis / wheel estimate | 0.3567 | 1.1360 |
| Wheel estimate / command | 0.7280 | 0.8973 |

The chassis reached 101.93% of the requested rate while the wheel estimate reached 89.73%. Ratios of these summary medians can exceed one. They cannot identify a Coulomb friction coefficient or decompose instantaneous slip.

The [fitter](husky_calibrate.py) estimates motion from wheel data. Applying the candidate also changes what the wheels are asked to do. A refit of the calibrated drive suggested **2.447522** as an absolute separation multiplier. Do **not** multiply it by 2.718703. For that historical `physical` simulator configuration, retain 2.718703 as a comparison until new drives establish a better value; it is not the current lightweight default.

## Where the Husky turns

The instantaneous center of rotation is the point with zero velocity in the current planar rigid-body motion. Its location can differ from both the chassis midpoint and the center of mass. Four-wheel skid steering involves lateral sliding during turns. Contact forces, tire deformation, normal loads, terrain, actuator response and speed can shift the pivot. The arm and payload might redistribute the load, but these tests do not establish the cause.

### Find the signed offset

Place the origin $B$ at `base_forward_link`. Positive $x$ points forward, positive $y$ points left and positive $\omega$ turns counterclockwise. For $\omega\ne 0$, the ICR coordinates $(c_x,c_y)$ satisfy

$$
c_x=-\frac{v_y}{\omega},\qquad c_y=\frac{v_x}{\omega},
\qquad
v_x=\omega c_y,\qquad v_y=-\omega c_x.
$$

A pivot ahead of $B$ makes the midpoint move right during a counterclockwise spin and left during a clockwise spin. This lateral velocity appears in GT.

For a short steady interval, let $(X,Y)$ be the body translation from the [planar pose logarithm](README.md#2-measure-the-same-motion-from-the-reference) and $\Delta\theta$ the unwrapped yaw increment. The script robustly fits the slopes in

$$
-Y \approx c_x\,\Delta\theta,\qquad X\approx c_y\,\Delta\theta.
$$

In `report.json`, check `fit.spin_center` and `held_out.spin_center`. Compare `cw`, `ccw` and `both` using `x_forward_m` and `y_left_m`. Near zero yaw the ratios become unreliable. A fitted center describes the observed motion over the selected windows. The simulator need not contain a fixed joint at that point.

### Steady spin results

Both runs used $\mu=0.6$. Each fit used 48 steady spin windows.

| Run | Forward $c_x$ | Left $c_y$ |
|---|---:|---:|
| Nominal controller, validation | +0.13201 m | +0.01887 m |
| Calibrated controller, fresh drive | +0.12656 m | +0.02080 m |
| Calibrated median absolute deviation (MAD) | 0.03832 m | 0.01428 m |

The forward estimate changed by about **5.5 mm**, compared with a 38.32 mm window-to-window MAD on the calibrated run. MAD describes spread. It does not give a confidence interval.

The [earlier 52° example](README.md#turning-center) uses a 14.3 cm chord to find the **distance** from the base to the pivot, 16.3 cm. The table above gives **signed coordinates from different runs**. For the calibrated run the distance is $\sqrt{0.12656^2+0.02080^2}\approx 0.1283$ m.

### What a 13 cm forward pivot predicts

Take $d_x=0.13$ m and an **achieved** yaw rate of $+0.30$ rad/s. Then

$$
v_y=-d_x\omega=-0.13(0.30)=-0.039\ \mathrm{m/s}.
$$

If the pivot remains fixed and the small lateral offset is ignored, the midpoint ends an achieved 180° spin about $2d_x=0.26$ m from its start. This is a geometric prediction. The experiment did not independently measure that endpoint.

Only the forward coordinate is held constant in this first model. During arcs, $c_y=v_x/\omega$ changes with the turning radius. Even $c_x$ may vary with speed, action, terrain, load and slope. **Keep `base_forward_link`, the footprint, the sensor extrinsics and the wheel coordinates unchanged.**

## Ground truth, wheel odometry and the EKF

The standalone MuJoCo launch in `ground_truth` mode has two separate paths.

| Source | Processing | Output |
|---|---|---|
| `/husky/simulator/floating_base_state` | `gt_odom_to_tf` forwards the simulated pose and rotates world-frame linear velocity into the body frame | `/husky/localization/odometry` and the `odom` → `base_forward_link` transform |
| Measured wheel motion | `DiffDriveController` integrates differential-drive motion | `/husky/platform/odom` with wheel TF disabled in this mode |

The standalone GT path bypasses the extended Kalman filter (EKF). The wheel model publishes forward speed and yaw rate and assumes zero lateral speed. Leave the measured GT $v_y$ intact. Even perfect knowledge of the present pose cannot make a unicycle model predict future lateral motion.

If a navigation stack is running, check topic remappings and which node publishes each transform. When testing Gazebo's EKF, inspect the input selection and covariances. Treating wheel odometry's $v_y=0$ as highly certain can suppress simulated lateral motion. An estimate derived from wheel yaw shares information with that yaw measurement. Account for the correlation before fusing both, and validate against an independent trajectory.

## Proposed wheel odometry extension

**Status — design for an offline test.** The controller described here has no `icr_offset_x` parameter. A future implementation could add it in meters, defaulting to zero for compatibility. Try $+0.13$ m only in a matched physical-profile comparison. Keep the existing wheel command equations and physical geometry.

Retain the wheel estimates $\hat v_x$ and $\hat\omega$. Add the lateral estimate

$$
\hat v_y=-d_x\hat\omega.
$$

### Integrate a constant body twist

Over duration $\Delta t$, set $\delta=\hat\omega\Delta t$, $\Delta x_b=\hat v_x\Delta t$ and $\Delta y_b=-d_x\delta$. For $\delta\ne0$, define

$$
A=\frac{\sin\delta}{\delta},\qquad B=\frac{1-\cos\delta}{\delta}.
$$

Apply the planar exponential to get local displacement, then rotate it into the world using the initial heading $\theta_0$.

$$
\Delta x_{\mathrm{local}}=A\Delta x_b-B\Delta y_b,
\qquad
\Delta y_{\mathrm{local}}=B\Delta x_b+A\Delta y_b
$$

$$
\begin{bmatrix}\Delta x_{\mathrm{world}}\\ \Delta y_{\mathrm{world}}\end{bmatrix} =
R(\theta_0)
\begin{bmatrix}\Delta x_{\mathrm{local}}\\ \Delta y_{\mathrm{local}}\end{bmatrix},
\qquad
\theta_1=\theta_0+\delta
$$

Use stable limits near zero, $A\to1$ and $B\to0$. Publish body $v_y$ in `Odometry.twist.twist.linear.y` and review its covariance with yaw rate. Handle open- and closed-loop paths, resets, rolling velocity means, parameter updates and timing consistently.

### Test it before changing the controller

1. Replay identical recorded wheel feedback through nominal odometry, calibrated unicycle odometry and calibrated odometry with the ICR term.
2. Compare trajectory position, yaw and body velocity errors against independent GT on held-out maneuvers.
3. Test zero offset, both spin directions, arcs, near-zero angles, reset behavior and frame signs. Zero offset should reproduce the original model.
4. Prefer direct joint positions. The fitter's `--source odom` fallback assumes [standard differential-drive integration](README.md#when-an-old-bag-contains-only-wheel-odometry-and-a-reference). Review that inversion before using it with corrected odometry.

This extension would change the wheel estimate. It would leave the physical pivot and GT pose untouched. In this model, lateral speed follows yaw rate, and the platform has no independent lateral command to cancel it. Changing the actual pivot would require changes in ground interaction, load, actuation or trajectory control.

An outer chassis-velocity feedback loop could address forward and yaw tracking separately. It would need independent measurements, anti-windup, actuator limits, latency and stability tests, and consistent training labels. Defer that change while studying terrain effects.

## Proposed MPPI models

For traversability-aware model predictive path integral control (MPPI), keep the state $(x,y,\theta)$ at `base_forward_link` and two control inputs $u=(v_{\mathrm{cmd}},\omega_{\mathrm{cmd}})$. Each rollout predicts lateral motion from the selected model.

| Model | Predicted $v_x$ | Predicted $\omega$ | Predicted $v_y$ |
|---|---|---|---|
| A · Calibrated unicycle | $v_{\mathrm{cmd}}$ | $\omega_{\mathrm{cmd}}$ | $0$ |
| B · Traction-aware unicycle | $r_v v_{\mathrm{cmd}}$ | $r_\omega\omega_{\mathrm{cmd}}$ | $0$ |
| C · ICR only | $v_{\mathrm{cmd}}$ | $\omega_{\mathrm{cmd}}$ | $-d_x\omega$ |
| D · Traction and ICR | $r_v v_{\mathrm{cmd}}$ | $r_\omega\omega_{\mathrm{cmd}}$ | $-d_x\omega$ |

Use the **predicted or achieved yaw rate** in the lateral term. For model D this gives $v_y=-d_x r_\omega\omega_{\mathrm{cmd}}$. The world-frame dynamics are

$$
\dot x=v_x\cos\theta-v_y\sin\theta,\qquad
\dot y=v_x\sin\theta+v_y\cos\theta,\qquad
\dot\theta=\omega.
$$

### Fit and compare the models

- For the historical `physical` simulator configuration, start with $d_x=0.13$ m as a rounded flat-ground simulation estimate. Fit and validate it on separate trajectories. Check the residual forward motion during spins because this approximation omits the smaller lateral ICR offset.
- A fixed offset cannot explain cross-slope sliding when $\omega=0$. A future model could estimate residual $v_y$ or jointly predict $(v_x,v_y,\omega)$ and uncertainty using terrain, action and state.
- Compare A through D with the same controller configuration, commands, trajectories and prediction horizons. Compare A with C and B with D to isolate the effect of the ICR term.
- Measure position and yaw error at several horizons before evaluating closed-loop navigation. Collision checks and wheel–terrain sampling must use the same predicted base pose and unchanged footprint. Test any additional penalty for the same effect separately to avoid counting it twice.

These are proposed experiments. No performance gain or novelty has been established.

### Labels for a command-driven predictor

For time-aligned commands and GT, with denominators sufficiently far from zero,

$$
r_v=\frac{v_{x,\mathrm{GT}}}{v_{\mathrm{cmd}}},
\qquad
r_\omega=\frac{\omega_{\mathrm{GT}}}{\omega_{\mathrm{cmd}}}.
$$

Here $r_v$ and $r_\omega$ are dimensionless velocity ratios. The wheel radius $r$ in the controller equations has units of meters.

Define exactly where commands are recorded. Account for transients, delays, saturation, low commands and estimator uncertainty. Ratios above one are possible. Clipping them to $[0,1]$ needs justification. Flat-ground factors near one apply only in the tested command range.

Recollect or recompute labels after changing the controller calibration. Reusing the earlier factors could compensate the nominal angular loss twice. Preserve wheel identity and frame conventions during both terrain sampling and label extraction.

## Frame and wheel mapping

The driving frame `base_forward_link` shares its origin with `base_link`. The [platform model][assembly] rotates them by $\pi$ radians about $z$.

```xml
<joint name="base_forward_to_base_joint" type="fixed">
  <origin xyz="0 0 0" rpy="0 0 ${M_PI}"/>
  <parent link="base_forward_link"/>
  <child link="base_link"/>
</joint>
```

Both $x$ and $y$ reverse. The vertical axis and positive yaw direction stay the same. A pivot 0.13 m ahead in `base_forward_link` has $x=-0.13$ m in `base_link`. Reverse both coordinates when transforming an old estimate between these frames.

The joint names follow the original chassis axes. The [simulation controller YAML][simcfg] already accounts for the side reversal.

```yaml
left_wheel_names:  ['front_right_wheel_joint', 'rear_right_wheel_joint']
right_wheel_names: ['front_left_wheel_joint', 'rear_left_wheel_joint']
base_frame_id: base_forward_link
```

| Physical position in the driving frame | Original joint name | Controller side |
|---|---|---|
| Front left | `rear_right_wheel_joint` | Left |
| Front right | `rear_left_wheel_joint` | Right |
| Rear left | `front_right_wheel_joint` | Left |
| Rear right | `front_left_wheel_joint` | Right |

**Keep the existing side assignment.** The script reads both groups from the active YAML when supplied. Check joint axes, actuator interfaces, positive forward motion and positive yaw before assigning wheel-speed signs. Map terrain patches, load calculations, training inputs and ICR signs to physical positions in `base_forward_link`.

## Validation checklist

### MuJoCo and recording quality

- [ ] Verify loaded contacts and friction. If needed, repeat $\mu=1.0$ with matched commands and feedback sources.
- [ ] Test separation multiplier 2.718703 at several angular speeds and radii in both directions. Control acceleration, payload and ground. Compare chassis motion with wheel estimates and check actuator saturation.
- [ ] Investigate conflicting `dynamic_joint_states` positions at duplicate header timestamps. Check publisher count, `/clock`, controller update timing, pauses, resets and bridge synchronization. Preserve conflicting samples for diagnosis. The `--source odom` workaround leaves the cause unresolved.
- [ ] Explain the wheel yaw medians of 0.2184 and 0.2692 rad/s for a 0.3000 rad/s command. Align post-limiter commands, actual wheel feedback and GT. Check limits, actuator tracking, odometry timing and reconstruction assumptions.

### Motion model

- [ ] Validate a constant $d_x$ on held-out rollouts including arcs. Quantify uncertainty and sensitivity to speed, direction, load and terrain before learning a variable offset.
- [ ] If the offline tests support it, implement an optional zero-default ICR correction with regression tests. Preserve wheel commands and GT behavior.
- [ ] Evaluate lateral motion in MPPI separately from any changes to wheel odometry.

### Reproducibility

- [ ] Use independent simulator ground truth. Repeat matched forward, reverse, spin and arc maneuvers at several speeds.
- [ ] Verify frame signs and TF ownership before comparing estimates.
- [ ] Keep separate YAMLs for each backend. Preserve the shared `default_sim.yaml`. Save each run's controller, world, robot profile, software revision, original bags and held-out results.

## Repository references

The vendored ROS 2 controller implements the wheel command conversion and odometry integration.

| Purpose | Repository files |
|---|---|
| Controller package and command conversion | [diff_drive_controller][package] · [diff_drive_controller.cpp][controller] |
| Integration and proposed parameter registration | [odometry.cpp][odom] · [diff_drive_controller_parameter.yaml][schema] |
| Wheel groups and fixed transform | [Controller default_sim.yaml][simcfg] · [10_platform_assembly.xacro][assembly] |
| Calibration tools | [wheels_calibration][calibration] · [Bundled fitter](husky_calibrate.py) |
| MuJoCo profile and launch | [Profile default_sim.yaml][profile] · [mujoco_united.launch.py][launch] |
| Ground truth and overrides | [gt_odom_to_tf.py][adapter] · [controller_overrides.yaml][overrides] |
| Contact settings | [ground.xml][ground] · [tire_contact.xml][tires] |

## Current decision

Use the complete lightweight frozen navigation defaults for controlled simulator development. Validate the new backend-specific wheel candidates online and across terrains before treating them as general calibration. Preserve `base_forward_link`, wheel mapping, GT localization and the controller command equations. Use the `physical` simulator configuration for load-dependent ICR studies. Test ICR correction separately in odometry and MPPI.

[Back to the main guide](README.md) · [Check a calibration result](README.md#check-the-result)

[package]: ../../ros2_ws/src/third_party/ros2_controllers_humble/diff_drive_controller
[controller]: ../../ros2_ws/src/third_party/ros2_controllers_humble/diff_drive_controller/src/diff_drive_controller.cpp
[odom]: ../../ros2_ws/src/third_party/ros2_controllers_humble/diff_drive_controller/src/odometry.cpp
[schema]: ../../ros2_ws/src/third_party/ros2_controllers_humble/diff_drive_controller/src/diff_drive_controller_parameter.yaml
[simcfg]: ../../ros2_ws/src/mybotshop/hsky_description/urdf/config/controllers/default_sim.yaml
[assembly]: ../../ros2_ws/src/mybotshop/hsky_description/urdf/model/10_platform_assembly.xacro
[calibration]: ./
[profile]: ../../ros2_ws/src/mybotshop/hsky_mujoco/config/profiles/default_sim.yaml
[launch]: ../../ros2_ws/src/mybotshop/hsky_mujoco/launch/mujoco_united.launch.py
[adapter]: ../../ros2_ws/src/mybotshop/hsky_mujoco/scripts/gt_odom_to_tf.py
[overrides]: ../../ros2_ws/src/mybotshop/hsky_mujoco/config/controller_overrides.yaml
[ground]: ../../ros2_ws/src/mybotshop/hsky_mujoco/worlds/ground.xml
[tires]: ../../ros2_ws/src/mybotshop/hsky_mujoco/config/tire_contact.xml
