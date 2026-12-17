# hsky_description

The [unified Xacro](urdf/hsky_unified.urdf.xacro) describes the Husky A200, xArm6,
Robotiq 2F-140 gripper and sensors for Gazebo Fortress and MuJoCo. The
[arm Xacro](urdf/hsky_manipulator.urdf.xacro) provides a standalone model for
visualization. Both use the packaged meshes and link inertias.

## Visualization

Source the built ROS 2 workspace, then choose a viewer.

```bash
ros2 launch hsky_description view_unified.launch.py
ros2 launch hsky_description view_unified.launch.py backend:=mujoco top_accessory:=basket_lid
ros2 launch hsky_description view_arm_unified.launch.py backend:=gazebo
```

Each command opens RViz, `robot_state_publisher` and a joint state GUI.
Set `run_joint_state_gui:=false` for the headless joint state publisher.
The viewers select model conventions without starting physics. To run a
simulation, use the [Gazebo](../hsky_gazebo/README.md) or
[MuJoCo](../hsky_mujoco/README.md) launcher.

## Package layout

| Directory | Contents |
| --- | --- |
| [urdf/model](urdf/model) | Geometry, inertias, joints and frames. Numbered groups 10, 20 and 30 describe the platform, sensors and manipulator. |
| [urdf/control](urdf/control) | Joint interfaces shared across simulators and Gazebo system declarations |
| [urdf/sim](urdf/sim) | Simulator selection, Gazebo sensor and controller plugins, MuJoCo system declaration |
| [urdf/config](urdf/config) | Controller profiles, arm kinematics, inertias and joint dynamics |
| [config](config) | Frozen poses, static mass estimates and Twist Mux settings |

## Top-level Xacro interface

These defaults apply to direct expansion of `hsky_unified.urdf.xacro`. The
[Gazebo profile](../hsky_gazebo/config/profiles/default_sim.yaml) and
[MuJoCo profile](../hsky_mujoco/config/profiles/default_sim.yaml) select their own
controller YAMLs, enable base control and default to a lidded basket and a
fixed manipulator pose for navigation.

| Parameter | Default | Description |
| --- | --- | --- |
| `namespace` | `husky` | Gazebo topic and controller namespace |
| `backend` | `gazebo` | Select `gazebo` or `mujoco` |
| `use_control` | `false` | Emit `ros2_control` systems for the selected simulator |
| `use_manipulator` | `true` | Include the arm, gripper and optional wrist camera |
| `use_manipulator_control` | `true` | Export arm and gripper control interfaces if the arm and control are enabled |
| `use_imu` | `true` | Enable the Gazebo chassis IMU sensor. Its frame remains in the model. |
| `use_hokuyo` | `true` | Enable the Gazebo Hokuyo sensor. Its frame remains in the model. |
| `use_ouster` | `true` | Include the Ouster measurement frame and enable the Gazebo lidar |
| `use_ouster_imu` | `true` | Include the internal IMU frame and enable the Gazebo IMU when `use_ouster` is enabled |
| `use_wrist_camera` | `true` | Include the wrist camera model and enable its Gazebo sensor |
| `use_basket_camera` | `true` | Enable the Gazebo camera sensor when either basket is present |
| `use_wheel_contacts` | `true` | Enable Gazebo wheel contact sensors |
| `use_wheel_slip` | `false` | Enable the empirical Gazebo WheelSlip plugin |
| `inertial_profile` | `lightweight` | Scale accessory masses and inertias by `1e-4`, or select `physical` for unscaled estimates |
| `manipulator_inertial_profile` | `inherit` | Optional arm-only inertial override |
| `top_accessory` | `none` | Select `none`, `basket` or `basket_lid` |
| `front_storage_box_divider` | `true` | Fit the divider in either basket |
| `controllers_config` | `urdf/config/controllers/default_sim.yaml` | Parameters passed to the Gazebo control plugin |
| `xarm_kinematics_file` | `urdf/config/xarm6/kinematics/default.yaml` | Arm joint origins |
| `xarm_dynamics_file` | `urdf/config/xarm6/dynamics/rigid.yaml` for Gazebo, `default_mujoco.yaml` in the same folder for MuJoCo | Arm damping, friction and initial positions |

To inspect the MuJoCo control declaration, run the following command.

```bash
xacro "$(ros2 pkg prefix --share hsky_description)/urdf/hsky_unified.urdf.xacro" \
  backend:=mujoco use_control:=true
```

With the manipulator enabled and controlled, Gazebo creates three
`ign_ros2_control/IgnitionSystem` instances for the platform, arm and gripper.
MuJoCo uses one `mujoco_ros2_control/MujocoSystemInterface` with velocity
commands for four wheels and position commands for six arm joints and
`gripper_finger_joint`. The MuJoCo launcher supplies the MJCF scene and
controller settings separately.

Disabling manipulator control in Xacro alone removes its interfaces. The
simulator launchers also fix its joints at the pose from
[frozen_pose.yaml](config/manipulator/frozen_pose.yaml) when configured for
navigation. To omit the entire manipulator, use `use_manipulator:=false`.

## Frames and mounting

The navigation and odometry convention uses `base_forward_link`. Its child
`base_link` has a yaw offset of π radians. Wheel joints use axis `0 -1 0` in
their local frames. The controller's left wheel group contains the two joints
named `*_right_wheel_joint` and conversely for the right group. Preserve that
mapping when editing controller profiles.

The arm and Ouster stand mount on `top_frame_link` above
`base_payload_mount_link`. The arm chain begins at `arm_mount_link` and
`arm_link_base`. The flange provides `tool0` and the gripper adapter.
The front Hokuyo mounts through `hokuyo_bracket_mount_link`,
`hokuyo_bracket_link` and `hokuyo_mount_link`.

Both simulators use the same [sensor assembly](urdf/model/20_sensor_assembly.xacro).
The Ouster frame `ouster_link` lies at the housing-bottom center. The measurement
frames have the following fixed origins relative to it.

| Frame | xyz (m) | rpy (rad) | Enabled by |
| --- | --- | --- | --- |
| `os_lidar` | `0 0 0.038195` | `0 0 π` | `use_ouster` |
| `os_imu` | `-0.002441 -0.009725 0.007533` | `0 0 0` | `use_ouster` and `use_ouster_imu` |

Gazebo publishes the internal IMU on `sensors/ouster/imu` in the robot
namespace. The separate chassis frame `base_imu_link` remains present even
when Ouster measurements are disabled. The Phidget housing mesh illustrates
the enclosure and does not locate the internal sensing element.

## Front basket

Select `top_accessory:=basket` for the open basket or `top_accessory:=basket_lid`
for the fixed lid. Both include a 10 mm divider. Set
`front_storage_box_divider:=false` to remove its visual, collision and inertial
contributions. Five convex meshes model the walls and floor.

In `base_link`, the outer floor lies at z = 0.104 m and the open walls end at
z = 0.25432 m. The box link origin at z = 0.26432 m corresponds to the top
of the optional 10 mm lid. The 363 × 418 mm lid rests on the shortened walls
and aligns with the top-frame surface.

Basket inertials use CAD volume integrals with assumed masses of 2 kg for the
shell and divider together and 0.5 kg for the lid. Both simulators share these
estimates. Regenerate saved COM estimates and revalidate wheel calibration
after changing the mass model.

Both basket options include a stand-mounted `basket_camera` D455 and its
bracket. Its optical axis points toward the basket, pitched approximately
51.2 degrees down. Selecting `top_accessory:=none` removes both the basket and
this camera. The wrist camera is independent.

## Graph generation

With Graphviz installed and the ROS 2 workspace built, run this from `ros2_ws`.

```bash
python3 src/mybotshop/hsky_description/docs/generate_model_graphs.py
```

The script expands the Gazebo model with control disabled and writes
`hsky_model_grouped.gv`, `hsky_model_grouped.pdf` and `hsky_model_grouped.png`
under this package's `docs/`. Joint nodes show parent-to-child XYZ and RPY
offsets.

## Model assets

The A200, xArm6, Robotiq and D455 meshes are [packaged with source and license
information](meshes/vendor/README.md). The arm uses
[the bundled xArm6 link inertias](urdf/config/xarm6/inertial/xarm6_type6_HT_BR2.yaml).
See the [sensor mesh guide](meshes/accessories/sensors/README.md) for the
parametric sensor proxies, dimensional references, STL units, coordinate
conventions and regeneration procedure.

### Saved center-of-mass estimates

Use `inertial_profile:=physical` for approximate physical-reference inertials.
The global `lightweight` profile scales every modeled accessory mass and inertia
by `1e-4` about the same local COM, leaving the chassis (46.034 kg) and four
wheels (2.637 kg each) unchanged.

Generate a [pose-specific COM estimate](config/mass_properties/README.md)
before enabling visualization. All bundled marker templates start disabled.
Gazebo accepts `use_center_of_mass:=true`. For a running simulation, the
standalone `center_of_mass.launch.py` selects nominal or physical estimates
according to the profile when `center_of_mass_mode:=auto`. The visualizer
has no effect on simulation dynamics.

### Independent manipulator inertials (simulation)

| `manipulator_inertial_profile` | Arm, gripper and wrist payload |
| --- | --- |
| `inherit` (default) | Follow the global profile. |
| `physical` | Use physical-reference masses and inertias. |
| `lightweight` | Multiply these masses and inertia tensors by `1e-4`, preserving local COMs. |

The override leaves the mounting frame, basket, chassis and its sensors unchanged,
including the basket camera. Geometry and controller gains are unchanged. For
ICR experiments, start with the frozen arm (`use_manipulator_control:=false`).
Very small inertias with articulated control have not been validated as a
physical model.

For a custom model, generate a separate offline mass and COM report.

```bash
D="$(ros2 pkg prefix --share hsky_description)"
xacro "$D/urdf/hsky_unified.urdf.xacro" backend:=mujoco \
  inertial_profile:=physical manipulator_inertial_profile:=lightweight \
  use_manipulator_control:=false top_accessory:=basket > /tmp/husky_light_arm.urdf
ros2 run hsky_description compute_center_of_mass.py /tmp/husky_light_arm.urdf \
  --frame base_forward_link --joints-yaml "$D/config/manipulator/frozen_pose.yaml" \
  --assume-zero --report-only --output-dir /tmp/husky_light_arm_com
```

The frozen pose supplies arm and gripper positions. The remaining wheel angles
are assumed zero. `--report-only` writes `report_custom.yaml` and leaves the
canonical estimates unchanged. Gazebo rejects saved COM visualization with
an explicit manipulator inertial override.
