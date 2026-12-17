# hsky_gazebo

`hsky_gazebo` provides the United Gazebo Fortress launch, simulation assets,
runtime helper nodes, and parameter files for the Husky/xArm setup.

For a Fortress-only build, select `--backend gazebo` in the [installation guide](../../../../documentation/installation_scripts/README.md). From the repository root in each fresh terminal, run `source documentation/scripts/source_repos.sh --backend gazebo`. Use `--backend all` if you built the combined platform.

## United simulation

```bash
ros2 launch hsky_gazebo fortress_united.launch.py
```

Both `cafe.sdf` (the default) and `cafe_pick_place.sdf` download the Café, Office Desk and Office Chair models from Gazebo Fuel unless already cached. To start without Fuel, use `world:=narrow_corridor`.

The default robot namespace is `/husky` and simulation time is enabled.
All top-level launch defaults are maintained in
`config/profiles/default_sim.yaml`. Explicit command-line arguments override
the profile values. Fortress always generates the Gazebo robot description.
Use `hsky_mujoco` to run a MuJoCo simulation. Both simulator defaults are
complete lightweight navigation models: frozen arm/gripper, basket with lid,
unchanged chassis/wheels, and native contacts. For manipulation, explicitly
enable arm control and select physical inertials (revalidate the controller).

The [12 paired worlds](../hsky_worlds/README.md) use the same aliases in Gazebo and MuJoCo. Five generated layouts include example navigation goals. Three additional static layouts and four scenes with movable objects expand the catalog.

```bash
ros2 launch hsky_gazebo fortress_united.launch.py world:=narrow_corridor
```

The five generated layouts have a clear start at the origin. Selecting a world preserves the default controller settings.

Gazebo opens the platform RViz for the robot, sensors and navigation. It does
not load the MoveIt MotionPlanning display. For arm planning with the basket,
build the MoveIt packages from the repository root in a fresh Humble shell.

```bash
bash documentation/installation_scripts/04_build_husky_workspace.sh --backend gazebo --with-pick-place
```

Run `source documentation/scripts/source_repos.sh --backend gazebo` in both runtime
terminals as shown above. If you built `all`, use `--backend all` for both
build and runtime. Start MoveIt with its dedicated RViz.

```bash
# Terminal 1
ros2 launch hsky_gazebo fortress_united.launch.py use_manipulator_control:=true inertial_profile:=physical top_accessory:=basket use_rviz:=false

# Terminal 2
ros2 launch hsky_moveit_config move_group.launch.py use_sim_time:=true top_accessory:=basket use_rviz:=true
```

Once MoveIt is ready, use **Interact** in its RViz to drag the marker at `tool0`,
then click **Plan** to preview the trajectory and **Execute** to move the simulated arm.
For noninteractive tests, omit `use_rviz:=true` in the MoveIt launch.

Gazebo selects
`default.yaml` for arm control and `default_rigid.yaml` for a parked arm. An
explicit `xarm_dynamics_file` takes precedence.

Bringup expands the Xacro once and prepares the enabled Filtering, Local EKF,
and command-arbiter inputs before it starts Gazebo. Gazebo creates the
Controller Manager when the robot spawns, using the
[calibrated Gazebo controller parameters](../hsky_description/urdf/config/controllers/calibrated_gazebo.yaml) by default. Select `default_sim.yaml` explicitly for a fresh nominal wheel calibration.
After a successful spawn, the Gazebo launch starts the selected Controller
Spawners and `twist_mux`. `use_twist_mux` can also enable command selection
when `use_control` is off. A failed spawn triggers launch shutdown.

### Main launch arguments

| Argument | Default | Purpose |
| --- | --- | --- |
| `namespace` | `/husky` | Robot namespace |
| `world` | `cafe.sdf` | Gazebo world |
| `auto_start` | `true` | Start simulation immediately |
| `headless` | `false` | Run without the Gazebo GUI |
| `render_engine` | `ogre2` | Rendering engine; use `ogre` on WSL if Ogre2 crashes |
| `use_control` | `true` | Enable ros2_control and controller spawners |
| `use_manipulator` | `true` | Include the physical arm, gripper and optional wrist camera; false removes them |
| `manipulator_inertial_profile` | `inherit` | Arm-only inertial profile: inherit, physical, lightweight |
| `use_manipulator_control` | `false` | Enable arm/gripper control; false with auto physically freezes their joints when present |
| `frozen_pose_file` | shared `config/manipulator/frozen_pose.yaml` | Navigation-only joint pose (rad) |
| `arm_joint_state_source` | `auto` | Auto uses controller feedback or fixed manipulator joints; `external` retains an articulated model with external JointState and local arm control disabled |
| `use_imu` | `true` | Enable the simulated IMU |
| `use_hokuyo` | `true` | Enable the simulated Hokuyo |
| `use_hokuyo_self_filter` | `true` | Run the stack static-Box Hokuyo chain |
| `use_ouster` | `true` | Enable the simulated Ouster and bridge |
| `use_ouster_imu` | `true` | Enable the Ouster internal IMU and bridge; ignored when Ouster is disabled |
| `use_ouster_self_filter` | `true` | Run Ouster URDF self-filtering (chassis-only mask when the arm is absent) |
| `use_lidar_fusion` | `true` | Fuse filtered Ouster + filtered Hokuyo clouds when both LiDAR sources are enabled |
| `obstacle_cloud_topic` | Obstacle Filter YAML | Override the final obstacle cloud output. Use the same Topic for Navigation's obstacle input |
| `use_wrist_camera` | `true` | Enable the simulated wrist camera and its bridges |
| `use_basket_camera` | `true` | Enable the simulated basket camera and its bridges when a basket is installed |
| `use_wheel_contacts` | `false` | Publish contact messages for all four wheels |
| `use_wheel_slip` | `false` | Enable optional empirical WheelSlip (independent of contact sensors) |
| `top_accessory` | `basket_lid` | Choose `none`, `basket`, or `basket_lid`. Both box variants include the stand-mounted camera. |
| `front_storage_box_divider` | `true` | Fit the removable divider in either front storage box configuration. Set to `false` for one compartment. |
| `use_rviz` | `true` | Start RViz |

The default `use_wheel_slip:=false` uses native frictional contacts. Set
`use_wheel_slip:=true` to restore the previous plugin settings (lateral/longitudinal
compliance 0.05/0.02, nominal force 140 N per wheel). This is not a measured
wheel load. Frictional sliding remains possible with the plugin disabled; the
physics backend determines which contact settings are honored.
The checked-in multiplier 1.59825218 was fitted with the complete lightweight
frozen robot and native contacts on flat ground; online validation is pending.
See [ICR results](../../../../documentation/wheels_calibration/husky_calibration_icr_notes.md#lightweight-navigation-baseline). For fresh calibration, explicitly
select `default_sim.yaml`. The global lightweight profile preserves chassis and
wheel inertials and scales modeled accessories by `1e-4` (including gripper).

Select the basket with lid and its camera with:

```bash
ros2 launch hsky_gazebo fortress_united.launch.py \
  top_accessory:=basket_lid
```

### Initial arm pose

With `use_manipulator_control:=true`, set `initial_pose:=home` or `initial_pose:=slam` at launch to send one
trajectory to the arm controller. The default `initial_pose:=none` leaves
the arm at its spawn pose. The platform sends no initial trajectory when
arm control is disabled.

For a physically arm-free Husky (not a frozen arm):

```bash
ros2 launch hsky_gazebo fortress_united.launch.py world:=flat.sdf \
  use_manipulator:=false inertial_profile:=physical top_accessory:=basket \
  odom_mode:=ground_truth use_rviz:=false
```

Arm/gripper control, initialization and wrist camera/bridges are disabled
implicitly. The default Ouster preset switches to `ouster_sim_base_only.yaml`;
custom presets must refer only to links in the reduced model. The arm mount,
basket and chassis sensors remain. Initial arm poses, external arm JointState
and the built-in pick worlds are incompatible; do not start MoveIt or pick/place.
Saved full-robot COM configurations are not valid for this model: supply an
explicit matching `center_of_mass_config` if visualization is enabled.
See [three model configurations and COM calculation](../hsky_mujoco/README.md#optional-manipulator-both-simulators)
and [wheel calibration](../../../../documentation/wheels_calibration/README_simulations.md).

For a mass-only comparison with the frozen arm and its wrist camera retained:

```bash
ros2 launch hsky_gazebo fortress_united.launch.py world:=flat.sdf \
  inertial_profile:=physical use_manipulator_control:=false \
  manipulator_inertial_profile:=lightweight top_accessory:=basket use_rviz:=false
```

See the [shared inertial override](../hsky_description/README.md#independent-manipulator-inertials-simulation)
for the full definition and offline COM reporting. Keep `use_center_of_mass:=false`
with explicit overrides.

For navigation-only use with the arm still installed, `use_manipulator_control:=false` with the default
`arm_joint_state_source:=auto` physically fixes the arm and gripper in the
shared `hsky_description/config/manipulator/frozen_pose.yaml` pose. The same
expanded/frozen URDF feeds Gazebo, robot_state_publisher and SelfFilter. All
links, mass properties, sensor frames and collision geometries remain in the
model; only base control and joint-state broadcasting are spawned. No synthetic
manipulator JointState is published. Choose a different `frozen_pose_file` (rad)
for a different fixed configuration; do not request `initial_pose` trajectories.
Do not start MoveIt or pick/place in this navigation-only mode. The shared
pose deliberately specifies gripper 0 rad; check wrist-bracket clearance.
Fixed-joint reduction can change internal self-contact pairs. The existing
pick/place bringup always requests an articulated manipulator. Saved COM reports
are pose-specific and are not recalculated automatically.

`arm_joint_state_source:=external` is a distinct articulated mode: publish
arm JointState on `platform/joint_states` from the external process, and ensure
those states reflect physical motion. The legacy `use_control:=false` with
`use_manipulator_control:=true` retains its TF-only publisher in auto mode.

In controlled simulation, `gripper_joint_states_for_tf` passes the measured Gazebo
follower joints to RSP on `platform/rsp_joint_states` under their URDF names.
RSP accepts these measurements at up to the default SIM controller rate of 150 Hz
so wrist and gripper TF follow motion and contact at the available feedback rate.
The controller publishes its original feedback on `platform/joint_states`.

With local arm control enabled, the gripper
initializer sends position 0.30 when the wrist camera is mounted so the finger
knuckles clear the bracket, or 0.68 with the camera removed. It uses maximum effort 0.0 and exits once the
Action succeeds. Set `initialize_gripper:=false` when another node commands
the startup opening, as in the pick and place demo. An unavailable controller, rejected goal, failed result or
timeout returns a nonzero exit code.

Base commands enter the controller on `platform/cmd_vel_unstamped`. With
`twist_mux` enabled, send a ROS command to `cmd_vel`. The Gazebo GUI still feeds
`gazebo_teleop/cmd_vel` through the Gazebo-to-ROS bridge and the same mux.

### Basket camera

`top_accessory:=basket` and `top_accessory:=basket_lid` install the camera model.
With `use_basket_camera:=true`, Gazebo publishes its RGB-D data and starts its
three ROS bridges. Set `use_basket_camera:=false` to keep the mounted geometry
and switch off the stream and bridges. The default accessory is `basket_lid`.
Select `top_accessory:=none` to omit the mount and sensor. The wrist camera
has its own switch.

Both cameras use the existing `hsky_d455_sim` settings, including the unchanged
0.5–5 m clipping range. The basket camera exposes the same ROS interfaces as
the wrist camera below the robot namespace:

- `basket_camera/color/image` and `basket_camera/color/camera_info`.
- `basket_camera/depth/image` and `basket_camera/depth/camera_info`.
- `basket_camera/points`.

CameraInfo and PointCloud2 use `ros_gz_bridge`. The build generates
`wrist_camera.yaml` and `basket_camera.yaml` from the same
[RGB-D bridge template](config/sensors/rgbd_camera.yaml.in). RGB and depth
images use `ros_gz_image` with the camera's image-transport remappings.

The pick-and-place world loads the Fortress Sensors system for both RGB-D
cameras. With `headless:=true`, Ogre2 renders offscreen using EGL. On WSLg
drivers that report `GL3PlusTextureGpu::copyTo`, the following command selects
Mesa software rendering for the simulator.

```bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch hsky_pick_place pick_place_sim.launch.py \
  headless:=true top_accessory:=basket use_basket_camera:=true
```

The bridges offer reliable QoS. Use reliable subscribers to receive the full
640 × 480 RGB images, depth images and point clouds over a local DDS connection.

## LiDAR interfaces and filtering

All ROS LiDAR scan/cloud interfaces use `sensors/lidar/{ouster,hokuyo,fused}`
below the robot namespace. Gazebo transport names remain unchanged in the URDF
and the bridge `gz_topic_name`; only the ROS bridge names are remapped.
Ouster IMU remains `sensors/ouster/imu`.

| Topic suffix below `sensors/lidar/` | Producer / meaning |
| --- | --- |
| `ouster/points_raw` | Raw Ouster PointCloud2 from the bridge |
| `ouster/scan_raw` | Native Ouster LaserScan |
| `ouster/points_self_filtered` | Full original records after the robot geometry mask |
| `ouster/points_downsampled` | Record-preserving Voxel① after SelfFilter; MOLA/OctoMap input |
| `hokuyo/scan_raw` | Raw Hokuyo LaserScan |
| `hokuyo/points_raw` | Additional SIM-only raw PointCloud2, not the processing input |
| `hokuyo/scan_self_filtered` | Self-filtered LaserScan, retaining beam indices |
| `hokuyo/points_self_filtered` | Projected self-filtered cloud for Fusion |
| `fused/points_merged` | Synchronized, TF-aligned XYZ concatenation |
| `fused/points_obstacles` | Envelope rejection → ROI → Height → Voxel② |

The United launch uses `hsky_self_filtering_ros/lidar_filtering.launch.py`.
It starts the two sensor filters, the independent `hsky_lidar_fusion` node and
the separate `pointcloud_obstacle_filter_node`. The Fusion package performs no
SelfFilter, ROI, Height or Voxel processing.

Fusion, MOLA and OctoMap use `ouster/points_downsampled`. The full
`ouster/points_self_filtered` cloud remains available for inspection.

```bash
ros2 launch hsky_gazebo fortress_united.launch.py
ros2 topic hz /husky/sensors/lidar/ouster/points_downsampled
ros2 topic hz /husky/sensors/lidar/fused/points_obstacles
```

`use_ouster_self_filter` and `use_hokuyo_self_filter` control the local filter
processes. `use_lidar_fusion:=false` disables both Fusion and its post-cleanup.
If local filters are disabled while Fusion stays enabled, the caller must
provide the corresponding filtered topics from another bringup.

Filter presets are owned by `hsky_self_filtering_ros/config/`. Override
with `ouster_self_filter_config` / `hokuyo_self_filter_config`. Fusion's
configuration is owned by `hsky_lidar_fusion/config/fusion.yaml` and may be
overridden with `lidar_fusion_config`. The `post_fusion_cleanup_config` argument
selects the parameters for `hsky_obstacle_filtering`.

## Local odometry modes

`fortress_united.launch.py` provides two mutually exclusive local odometry
modes:

- `odom_mode:=ekf` starts `ekf_local_odom` from
  [fortress_united.launch.py](launch/fortress_united.launch.py). Its
  [SIM settings](config/localization/ekf_local_odom.yaml) fuse wheel forward velocity
  and yaw rate with the chassis IMU yaw rate. The EKF publishes
  `odom -> base_forward_link`.
- `odom_mode:=ground_truth` (default) selects Gazebo as the publisher of
  `odom -> base_forward_link` and the canonical odometry topic.

The canonical output in both modes is:

```text
/<namespace>/localization/odometry
```

When local odometry is active, configure MOLA in REP-105 mode so MOLA owns
`map -> odom`, while the selected local source owns `odom -> base_forward_link`.
