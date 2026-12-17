# Husky on MuJoCo 4

| Task | Terminals | Run in order |
| --- | :---: | --- |
| [Simulate](#simulation-only) | 1 | `hsky_mujoco` |
| [Drive with the panel](#drive-the-base) | 1 | `hsky_mujoco` |
| [Drive from a terminal](#rviz-and-keyboard-driving) | 2 | `hsky_mujoco` → `teleop_twist_keyboard` |
| [Pick and place](#tabletop-pick-and-place) | 3 | `hsky_mujoco` → `hsky_moveit_config` → `hsky_pick_place` |

## Terminal setup

After [installation](INSTALL.md), run this from the repository root in **each fresh terminal**. Use the same `ROS_DOMAIN_ID` across terminals.

```bash
source documentation/scripts/source_repos.sh --backend mujoco
```

For the combined build, source `--backend all`. In the test commands below, use `log/all`, `build/all`, `install/all` and `HSKY_ENABLE_GAZEBO=1` for that build.

For missing scans or DDS discovery failures on WSL, see
[local simulation on WSL](INSTALL.md#local-simulation-on-wsl).

## Simulation only

```bash
ros2 launch hsky_mujoco mujoco_united.launch.py
```

MuJoCo shows the world and RViz shows the robot and its lidar. Twist Mux is enabled by default. The platform view does not load MoveIt. Use the dedicated MoveIt RViz for manipulation. Add `world:=cafe` for the furnished Café, or `headless:=true use_rviz:=false` for no windows. [Launch defaults](config/profiles/default_sim.yaml) · [Café credits](worlds/cafe_assets/ATTRIBUTION.md)

The [12 paired worlds](../hsky_worlds/README.md) use the same aliases in Gazebo and MuJoCo. Five generated layouts include example navigation goals. Three additional static layouts and four scenes with movable objects expand the catalog.

```bash
ros2 launch hsky_mujoco mujoco_united.launch.py world:=narrow_corridor
```

The new worlds are environment fragments (no robot, actuators or sensor plugins). The standard Husky model and calibrated navigation profile are composed at launch.

## Spawn pose

```bash
ros2 launch hsky_mujoco mujoco_united.launch.py x:=2.0 y:=-1.0 yaw:=1.57
```

`x`, `y`, `z` are metres and `yaw` is radians about world +Z. They set the
initial **base_forward_link** world pose (roll/pitch zero), not the ground or
`base_footprint` height. Defaults `(0, 0, 0.145, 0)` preserve the original Husky
spawn; `z` replaces the old 0.145 m offset, it is not added to it. Actual height
changes as the robot settles under gravity. Gazebo's default height is unchanged
and is not copied into MuJoCo. All four values must be finite. Choose a collision-free
spawn; no automatic terrain-height or collision correction is performed.

World fragments generate the robot with the selected free-joint initial pose;
pose is part of the robot cache key, so identical poses reuse cached assets.
The pinned bridge captures this initial state after hardware initialization;
`reset_world` with an empty keyframe and no overrides restores it (physics may
move the robot immediately when resumed). GT odometry/TF retains world coordinates.
The wheel mode still has its own planar odometry origin. Complete standalone MJCF
or MJB files retain their own initial state; non-default launch pose values are
rejected rather than silently ignored. Explicit default values are allowed.
The `world_launch` regression checks validation, launch arguments and cache keys;
`lidar_pipeline` checks nonzero spawn XY/yaw and native reset of the configured
pose, including Z and matching GT odometry/TF stamps.

## Inertial profiles

`inertial_profile:=physical` selects the shared
physical URDF masses and inertia tensors for the platform, arm and mounted
payloads. `inertial_profile:=lightweight` scales all modeled accessory masses
and inertias by `1e-4` while preserving chassis/wheel inertials and local COMs.
Both simulators default to lightweight with the complete frozen arm and basket lid.
For a standalone MJCF/MJB, explicitly enable arm control. Its own inertials
remain authoritative, so select a matching description and profile.
Mesh geometry is not a mass source. The physical profile is a
model estimate, not a calibrated measurement of the actual robot.

```bash
ros2 launch hsky_mujoco mujoco_united.launch.py inertial_profile:=physical top_accessory:=basket_lid
```

To change only manipulator inertials, keep `inertial_profile:=physical` and set
`manipulator_inertial_profile:=lightweight` (or `physical`; default `inherit`).
For example, retain the wrist camera and freeze the lightweight arm:

```bash
ros2 launch hsky_mujoco mujoco_united.launch.py world:=ground \
  inertial_profile:=physical use_manipulator_control:=false \
  manipulator_inertial_profile:=lightweight top_accessory:=basket use_rviz:=false
```

The explicit override requires a generated robot/world fragment. See the
[arm-only inertial profiles](../hsky_description/README.md#independent-manipulator-inertials-simulation)
for the scaling and separate COM report.

The existing MuJoCo actuator gains are unchanged. Lightweight articulated
simulation may be numerically stiff or unstable; do not treat it as validated
until the native stability regression and runtime driving checks pass. Use
physical for articulated manipulation and realistic validation. Saved COM reports are not regenerated
by launch; old mixed-profile URDFs cannot export nominal/physical COM files.

## Optional manipulator (both simulators)

| Configuration | `use_manipulator` | `use_manipulator_control` |
| --- | --- | --- |
| Articulated | `true` | `true` |
| Physically frozen (default) | `true` | `false` |
| Arm-free | `false` | Automatically `false` |

Use the same shared robot description for all three configurations:

```bash
# Arm-free Husky with the basket, frame and chassis sensors retained
ros2 launch hsky_mujoco mujoco_united.launch.py world:=ground \
  use_manipulator:=false inertial_profile:=physical top_accessory:=basket \
  odom_mode:=ground_truth use_rviz:=false
```

`use_manipulator:=false` removes the xArm, gripper, wrist camera and their mass,
collision geometry, joints and actuators. The arm mount, chassis, LiDAR and
selected basket remain. Only the base controller and joint-state broadcaster
are spawned; no frozen pose is required. The Ouster uses the arm-free chassis
mask with the same filtered/downsampled topics. Use a non-pick world fragment;
standalone MJCF/MJB and pick worlds are rejected. Do not start MoveIt or a
pick task in this mode. Gazebo supports the same flag (see its [README](../hsky_gazebo/README.md#main-launch-arguments)).

For ICR comparisons, keep the same world, payload/accessory, physical profile,
spawn and controller multipliers across the three configurations. For new
nominal fits, add `controllers_config:=package://hsky_description/urdf/config/controllers/default_sim.yaml`.
The checked-in multiplier 3.19331496 was fitted with the complete lightweight
frozen robot on flat ground; online validation is pending. Revalidate it for
other models. See [ICR results](../../../../documentation/wheels_calibration/husky_calibration_icr_notes.md#lightweight-navigation-baseline). See [wheel calibration](../../../../documentation/wheels_calibration/README_simulations.md).

To calculate the arm-free URDF mass/COM, write the results to a separate directory
(do not overwrite the full-robot estimates):

```bash
D="$(ros2 pkg prefix --share hsky_description)"
xacro "$D/urdf/hsky_unified.urdf.xacro" backend:=mujoco \
  inertial_profile:=physical top_accessory:=basket use_manipulator:=false \
  > /tmp/husky_base_only.urdf
ros2 run hsky_description compute_center_of_mass.py /tmp/husky_base_only.urdf \
  --frame base_forward_link --assume-zero --output-dir /tmp/husky_base_only_com
```

## Navigation-only frozen manipulator

```bash
ros2 launch hsky_mujoco mujoco_united.launch.py world:=cafe \
  inertial_profile:=physical use_manipulator_control:=false
```

The simulator default is `use_manipulator_control:=false`. In this mode, both simulators
use the shared `hsky_description/config/manipulator/frozen_pose.yaml` (radians).
An override `frozen_pose_file:=/absolute/path/pose.yaml` must specify all six
arm joints and `gripper_finger_joint`; mimic joints follow their URDF relations.
The fixed pose is part of the expanded URDF, and therefore the existing MuJoCo
cache key. The robot's arm and gripper links, mass/inertia, geometry and sensor
frames remain; fixed-body fusion may change the internal body names. TF comes
from the same URDF, not synthetic joint feedback. Only the base controller and
joint-state broadcaster are spawned. Do not start MoveIt or pick/place.
Standalone MJCF/MJB and pick-enabled world fragments reject frozen mode.
Saved nominal/physical COM reports are not automatically regenerated for a
new pose. For a frozen URDF, the pose is encoded in the joint origins: calculate
COM without overriding those fixed joints. When using an articulated URDF,
`compute_center_of_mass.py --joints-yaml` accepts the new shared pose YAML.
The requested open gripper pose (0 rad) is retained even with the wrist
camera; verify geometry clearance, since the existing Gazebo initialization
opens to a different position with the wrist bracket installed. Fixed-body
fusion also changes internal self-contact opportunities. Native compiled-model
and simulator regressions are required before claiming physical equivalence or stable navigation.

## Native model mass/COM regression

After the [terminal setup](#terminal-setup), run the test from `ros2_ws` with `BUILD_TESTING=ON` in the build.

```bash
HSKY_ENABLE_MUJOCO=1 HSKY_ENABLE_GAZEBO=0 \
  colcon --log-base log/mujoco test --base-paths src --packages-select hsky_mujoco \
  --build-base build/mujoco --install-base install/mujoco --ctest-args -R '^mass_com$' \
  --event-handlers console_direct+
colcon --log-base log/mujoco test-result --test-result-base build/mujoco --verbose
```

The test uses the real `generate_scene`, the linked MuJoCo 4 library and the
installed `compute_center_of_mass.py`. Physical/lightweight × none/basket_lid
are compared at three articulated poses and the shared frozen pose (16 model
pose comparisons). A separate 2 kg world object verifies subtree isolation.
Mass is `body_subtreemass[base_forward_link]`; COM is `subtree_com` transformed
from world into that body frame. All mimic and wheel positions are set before
`mj_forward`. Fixed-body fusion is handled by comparing the complete subtree,
not per-link body names. The tolerances are 1e-3 kg mass, 1e-4 m Euclidean COM
error and 1e-4 absolute site-transform component error (allowing compiler/XML
rounding, not a physical calibration tolerance). The nonzero world spawn tests
the explicit world-to-body transform. Reports go to pytest output (also in
`build/mujoco/hsky_mujoco/ament_cmake_pytest/mass_com.txt`),
not the saved mass-property YAMLs. Each case prints both COMs and absolute
errors, plus the aggregate inertia-tensor residual about the COM and any
invalid raw principal-inertia triangles. The compiler uses `balanceinertia`
so its principal moments can differ; the residual also includes fusion and
serialization and does not uniquely identify individual corrections. No
inertial parameters are adjusted to satisfy the comparison.

The same test includes a short 2 s stationary hold with the actual actuator
gains for physical and lightweight basket_lid (articulated and frozen). It
requires finite state, no bad-state warnings, <=0.15 m horizontal drift and,
for articulated models, <=0.20 rad peak joint deviation and <=10 rad/s peak
joint speed. Frozen models must have no arm/gripper DOFs/actuators and preserve
all tested sensor/reference-site transforms relative to the base. This is a
numerical screening diagnostic, not proof of controller stability, arm tracking,
collision equivalence or real-world COM accuracy. A failing lightweight case
must be reported rather than silently switching masses or changing gains.

## LiDAR sampling and reproducible range noise

Built-in Ouster and Hokuyo use the selected `lidar_backend:=gpu|cpu` raycaster
with a shared ROS range/projection implementation. The Ouster publishes organized
1024 x 32 XYZ-only `PointCloud2` in `os_lidar`; Hokuyo publishes `LaserScan` in
`front_hokuyo_link`. Topics, QoS and simulation acquisition stamps are retained.
The Ouster's 1024 azimuths are `-pi + i*2*pi/1024` (no repeated +pi endpoint);
its elevation endpoints and Hokuyo's partial angular interval are inclusive.
The CPU plugin and GPU renderer both use the same explicit MJCF angle bounds.

```bash
ros2 launch hsky_mujoco mujoco_united.launch.py world:=cafe \
  lidar_backend:=gpu lidar_noise_stddev:=0.01 lidar_noise_seed:=42
# Exact raycaster output (no added noise):
ros2 launch hsky_mujoco mujoco_united.launch.py world:=cafe \
  lidar_backend:=cpu lidar_noise_stddev:=0.0
```

The default radial standard deviation is 0.01 m, matching the Gaussian noise
setting in Gazebo. Each valid ray receives independent zero-mean Gaussian noise
before XYZ projection. Negative/nonfinite/out-of-range returns stay invalid;
noisy ranges outside `[min_range, max_range)` are rejected, not clamped into
artificial surface hits (NaN XYZ / -1 LaserScan). Consequently the observed
noise distribution is censored near the range limits. Sigma must be finite and
nonnegative, and the seed an unsigned 32-bit integer. The random stream is keyed
by the seed, MuJoCo sensor index and acquisition stamp in nanoseconds; a repeated
acquisition on the same model/build produces the same samples, independent of
publisher drops. A world reset that preserves simulation time does not rewind
noise. Bit-identical draws across C++ standard libraries or changes to sensor
ordering are not promised. Noise is applied only at ROS publication, not to the
physics sensor or viewer's debug rays.

Built-in CPU uses the pinned upstream synchronous raycaster and the same Husky
publisher implementation as GPU. Custom MJCF models which declare their own
CPU sensors retain the upstream publisher and do **not** receive these noise
overrides (launch reports this limitation); custom sensor angle grids remain
owned by their MJCF. GPU custom sensors named `ouster` or `hokuyo` receive the
configured noise. The GPU and CPU intersection algorithms are different, so
matching angles/noise do not imply identical depth returns.

Both built-in scanners are instantaneous snapshots (Hokuyo `time_increment=0`);
there is no sequential spinning motion distortion, intensity, ring, or per-point
timestamp channel. The [Ouster filter preset](../hsky_lidar_filtering/hsky_self_filtering_ros/config/ouster_sim.yaml)
uses the `xyz` decoder.
For mapping use the existing `navigation_bringup.launch.py mode:=sim
sim_backend:=mujoco` MOLA profile: IMU LIO and gravity correction disabled,
`MotionCompensationMethod::None`, missing point stamps allowed. See
[MuJoCo navigation smoke test](../../autonomy/navigation_demo/src/README_MUJOCO.md).

Regression targets: `lidar_range_noise` (statistics, reproducibility, invalid
returns), `gpu_lidar_geometry` (radial geometry), `world_launch` (scoped noise
parameters and sensor angles), `lidar_pipeline` (CPU/GPU schema, TF at sensor
stamps, self-filter and downsampled cloud, wall and fused obstacles). These do
not establish physical Ouster noise calibration, CPU/GPU geometric equivalence,
or live MOLA startup; run the documented Café smoke test for mapping.

## Local odometry and TF

`odom_mode:=ground_truth` is the default, matching the Gazebo local odometry
interface. Both modes publish `localization/odometry` under the robot namespace
(change it with `local_odom_topic:=...`, a distinct relative topic).

| Mode | Canonical odometry source | Sole `odom` → `base_forward_link` TF owner |
| --- | --- | --- |
| `ground_truth` | `simulator/floating_base_state` via `gt_odom_to_tf` | GT adapter |
| `wheel` | `platform/odom` forwarded unchanged | `platform_velocity_controller` |

Wheel odometry remains on `platform/odom` in both modes for slip analysis.
The adapter does not publish wheel TF; no EKF is started. TF and TF static
remain on the namespaced `tf` and `tf_static` topics with unprefixed frame IDs.
For example:

```bash
ros2 launch hsky_mujoco mujoco_united.launch.py odom_mode:=ground_truth
# Stop the first launch before trying the alternative:
ros2 launch hsky_mujoco mujoco_united.launch.py odom_mode:=wheel
```

The [pinned bridge](https://github.com/ros-controls/mujoco_ros2_control/blob/5a53723b4007e7b78f4693f803ecd54a9c0b8203/mujoco_ros2_control/src/mujoco_system_interface.cpp#L431-L472)
uses `floating_base_joint` by default, publishes `nav_msgs/Odometry` with
`odom` as parent and the free-joint body as child, and defaults to the absolute
`/simulator/floating_base_state` topic. The simulator process remaps that topic
under the robot namespace (including its internal bridge node). For custom
URDF/MJCF/MJB inputs, keep that free joint and topic convention: its body must
be the URDF `base_forward_link` frame with the same origin and axes. The built-in
[generator](src/generate_scene.cpp) attaches the free joint directly to that
body; the initial spawn height is a world position, not a child-frame offset.
The adapter rejects unexpected frame IDs rather than silently relabeling them.

The bridge [copies free-joint qpos/qvel](https://github.com/ros-controls/mujoco_ros2_control/blob/5a53723b4007e7b78f4693f803ecd54a9c0b8203/mujoco_ros2_control/src/mujoco_system_interface.cpp#L1155-L1185).
Per [MuJoCo's free-joint convention](https://mujoco.readthedocs.io/en/stable/overview.html),
linear velocity is world-relative, angular velocity body-local. ROS Odometry
requires both in the child frame, so the adapter computes `v_body = R(q)^T v_world`
using the full quaternion and leaves angular velocity unchanged. No translation
or lever-arm correction is needed for the built-in model. Pose is kept in world
coordinates (including spawn height, roll and pitch); no initial-pose
normalization or finite differencing. The native covariance fields are retained
(the pinned GT source leaves them at zero; not a calibrated uncertainty estimate).

Odometry and its TF carry exactly the source simulation stamp, not receipt time.
LiDAR uses its acquisition stamp; the two rates need not be equal, so consumers
look up/interpolate TF at the LiDAR stamp. The adapter does not correct any
upstream state/stamp skew. Identical repeated samples during pause are suppressed
in GT mode. Changed state and backward stamps are accepted. The pinned
[reset_world implementation](https://github.com/ros-controls/mujoco_ros2_control/blob/5a53723b4007e7b78f4693f803ecd54a9c0b8203/mujoco_ros2_control/src/mujoco_simulation.cpp#L882-L956)
preserves simulation time; after a paused reset, resume/step for a new timestamp
before relying on TF lookups (a TF cache cannot represent both pre- and post-reset
poses at the same instant). Consumers must reset their own history on world resets
or time jumps as appropriate. Independent simulator processes still publish global
`/clock`; use separate ROS domains for independent simulations. Namespace isolation
of odometry/TF alone does not provide independent clocks in one domain.

### Regression checks

From `ros2_ws`, after sourcing and building the two overlays with MuJoCo enabled
and `BUILD_TESTING=ON`:

```bash
HSKY_ENABLE_MUJOCO=1 HSKY_ENABLE_GAZEBO=0 \
  colcon --log-base log/mujoco test --base-paths src --packages-select hsky_mujoco \
  --build-base build/mujoco --install-base install/mujoco \
  --ctest-args -R '^(world_launch|odom_math|odom_adapter|lidar_pipeline)$' \
  --event-handlers console_direct+
colcon --log-base log/mujoco test-result --test-result-base build/mujoco --verbose
```

`odom_math` tests yaw and simultaneous roll/pitch/yaw; `odom_adapter` exercises
canonical topics, two GT namespaces and a wheel namespace, TF ownership,
repeated stamps, a same-time reset and a backward stamp using synthetic messages.
`world_launch` checks both launch modes and controller overrides. The existing
GPU `lidar_pipeline` regression additionally checks the actual bridge/controller
odometry and matching TF, sensor-time TF lookup, both odometry modes, and a
paused world reset with a nonzero orientation. These checks do not establish
CPU LiDAR equivalence or fully independent multi-simulator clock isolation.

## Drive the base

```bash
ros2 launch hsky_mujoco mujoco_united.launch.py use_rviz:=false
```

**Husky Drive** sits in the upper-left corner of the MuJoCo viewer. It uses `xdotool` to find the viewer on X11 (including WSLg). Omit `use_rviz:=false` to also open RViz.

Hold a direction button or keep the pointer over the panel and use the arrow keys. Hold ↑ + ← for a forward left arc. Release ← to drive straight. Release all inputs, move off the panel, press Space or click **Stop** to stop driving.

The [drive panel](scripts/drive_panel.py) commands a linear speed of 0.160 m/s and a yaw rate of 0.389 rad/s.

### Command arbitration and headless operation

Twist Mux uses the unchanged [shared policy](../hsky_description/config/teleop/twist_mux.yaml).
All topics below are relative to the robot namespace:

| Source | Mux input | Priority |
| --- | --- | ---: |
| Navigation (final command, after any enabled safety stages) | `navigation_controller/cmd_vel` | 10 |
| External/direct Twist | `cmd_vel` | 40 |
| MuJoCo drive panel (graphical mode) | `mujoco_teleop/cmd_vel` | 50 |
| Keyboard | `keyboard_teleop/cmd_vel` | 100 |
| Optional joystick commands | `joy_teleop/cmd_vel` | 150 |
| Optional zero-velocity commands | `safety/cmd_vel` | 200 |

The simulation launch does not start publishers for the optional joystick,
zero-velocity or `platform/emergency_stop` lock inputs. The mux output is
`platform/cmd_vel_unstamped`, the wheel controller input. The default MuJoCo
launch starts no other publisher on that output. Do not send commands directly
to it while arbitration is enabled: external direct publishers bypass the mux.
Route external controllers (including MPPI) to an appropriate mux input instead.

```bash
# No simulator window, drive panel or RViz; Twist Mux still runs.
ros2 launch hsky_mujoco mujoco_united.launch.py headless:=true use_rviz:=false
# Explicit opt-out for tests that intentionally drive the controller directly.
ros2 launch hsky_mujoco mujoco_united.launch.py use_twist_mux:=false
```

In headless mode the GUI input retains the shared `gazebo_teleop/cmd_vel` name
and no drive panel is launched. The keyboard and navigation inputs work in both
modes. `headless` controls the simulator window; `use_rviz` remains independent.
Disabling the mux also disables the drive panel; it does not automatically
reroute navigation or keyboard commands to the controller.

To check the live graph (default namespace), run:

```bash
ros2 node info /husky/twist_mux
ros2 topic info -v /husky/platform/cmd_vel_unstamped
```

Expect one publisher (`twist_mux`) and the `platform_velocity_controller`
subscriber. The `world_launch` test covers default and explicit mux settings
in both graphical and headless modes; the headless `lidar_pipeline` regression
also checks the actual command graph and absence of GUI nodes.

### RViz and keyboard driving

With the same launch running, open a **second terminal**. This also works headless.

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

For a different robot namespace, [remap the full keyboard topic](../../third_party/teleop_twist_keyboard/README.md#run) before driving.

Focus the terminal. Use arrows to drive or pivot, `u` / `o` for forward arcs, `m` / `.` for reverse arcs, and `k` to stop.

## Tabletop pick and place

**1 · MuJoCo.** Wait for the controllers. Use `world:=cafe_pick_place` for the same task inside the Café.

```bash
ros2 launch hsky_mujoco mujoco_united.launch.py world:=tabletop use_manipulator_control:=true inertial_profile:=physical top_accessory:=basket use_rviz:=false
```

**2 · MoveIt and RViz.** Start the dedicated manipulation view. Keep the base stationary.

```bash
ros2 launch hsky_moveit_config move_group.launch.py use_sim_time:=true top_accessory:=basket use_rviz:=true
```

The dedicated RViz receives the semantic robot description and kinematics parameters from the MoveIt launch. Wait for the planning model and action servers to become ready. For noninteractive tests, omit `use_rviz:=true`.

**3 · Pick and place.** Once MoveIt is ready, run the task. Coordinates are metres in `arm_link_base` (RViz **Task axes**).

```bash
ros2 run hsky_pick_place pick_place --backend mujoco --pick 0.48 -0.12 0.10 --place-in-basket
```

For tabletop placement, replace `--place-in-basket` with `--place 0.48 0.12 0.10`. For a basket without a divider, add `front_storage_box_divider:=false` in terminal 1.
The task uses the scene observer. On a slow renderer or a host without hardware EGL,
add `use_lidar:=false` in terminal 1 to run the task without the scanners.

## Where to make changes

- [Launch defaults](config/profiles/default_sim.yaml) select the world, sensors,
  model and shared controller YAML. [The controller override](config/controller_overrides.yaml)
  disables wheel TF in the default GT mode; [wheel mode](config/controller_overrides_wheel.yaml)
  enables it. [Tire contact](config/tire_contact.xml)
  uses priority 0; ground and floor collision geoms use priority 1, so their friction
  controls wheel–terrain contacts.
- [The launch entry](launch/mujoco_united.launch.py) expands Xacro and starts
  controllers, filters and displays. RViz waits for successful controller activation.
- [scene.py](hsky_mujoco/scene.py) reads included world XML and combines the world,
  sensors and cached robot. [generate_scene.cpp](src/generate_scene.cpp) converts
  the robot from URDF to MJCF. Editing only a world keeps the cached robot.
- [The pick station](worlds/fixtures/pick_station.xml) enables the
  [observer](src/pick_scene_observer.cpp) used by [the task](../hsky_pick_place/README.md#follow-one-pick).

## Packages

`mujoco_ros2_control` connects the simulator to the ROS controllers. The platform starts the shared lidar filters. For packages and their interfaces, open the architecture page locally. [Package dependencies](../../../../documentation/system_architecture.html#dependencies) · [MuJoCo node wiring](../../../../documentation/system_architecture.html#nodes/mujoco)

<details>
<summary>Custom namespaces, worlds and sensors</summary>

- With `namespace:=lab`, the panel follows the namespace. Add `--ros-args -r /husky/keyboard_teleop/cmd_vel:=/lab/keyboard_teleop/cmd_vel` to the terminal keyboard command, `namespace:=lab` to MoveIt and `--namespace lab` to the task. Keyboard commands take priority over the panel. [Twist Mux policy](../hsky_description/config/teleop/twist_mux.yaml)
- `world:=` accepts a saved world fragment (`<mujocoinclude>`) or a complete model (`<mujoco>`) by path or `package://` URI. Fragments use the cached Husky model. The tabletop world enables contact-assisted grasping with `hsky_pick_scene_plugin`. [Ground](worlds/ground.xml) · [Tabletop](worlds/tabletop.xml)
- Ouster and Hokuyo use GPU lidar by default. Select `lidar_backend:=cpu` without hardware EGL, or `use_lidar:=false` to disable both. Husky's MuJoCo 4 implementation uses DFKI's GL depth-buffer lidar as its design reference. [DFKI implementation](https://github.com/dfki-ric/mujoco_ros2_control/blob/82b602bb8d46209aa2479c2cc7c6ecf5361f908c/mujoco_ros2_control/README.md#gl-depth-buffer-lidar) · [Husky sensor](src/gpu_lidar.cpp) · [ROS publisher](src/gpu_lidar_publisher.cpp)

</details>
