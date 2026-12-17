# hsky_lidar_fusion

PointCloud2 synchronization, TF alignment and finite XYZ concatenation.
The package accepts two PointCloud2 producers and has no dependency on
SelfFilter, Obstacle Filtering or robot Envelope geometry.

## Runtime contract

Default inputs are `sensors/lidar/ouster/points_downsampled` and
`sensors/lidar/hokuyo/points_self_filtered`; output is
`sensors/lidar/fused/points_merged`. ApproximateTime pairs inputs with queue 10
and 0.06 s slop. Inputs older than 0.5 s or over 0.1 s in the future are rejected.

Each cloud is transformed at its original timestamp through fixed Frame `odom`
into `base_footprint` at the newer input timestamp. Only finite XYZ is retained;
the concatenated output uses that newer timestamp. Ouster-specific fields remain
on the dedicated sensor outputs. A wall-time watchdog warns after 0.5 s without
successful publication; it sends no motion commands.

Robot masking and original-point Voxel I belong upstream. Envelope rejection,
ROI/Height and centroid Voxel II belong to the independent
[hsky_obstacle_filtering](../hsky_obstacle_filtering/README.md) package downstream.
The upstream `downsampling.enabled` switch changes the contents of
`points_downsampled`, while Fusion, MOLA and OctoMap keep their subscriptions.
Fusion does not provide a second before/after-Voxel routing switch.

## Launch and configuration

```bash
ros2 launch hsky_lidar_fusion lidar_fusion.launch.py mode:=sim
```

The standalone Launch always starts one Node. The sensor-processing composition
uses `use_lidar_fusion` to start or omit Fusion and downstream Obstacle Filtering
together. Both start by default if both sensors are enabled.

Launch arguments are `mode`, `config_file`, `namespace`, `ouster_topic`,
`hokuyo_topic`, `output_topic`, `target_frame`, `use_sim_time` and `use_namespaced_tf`.
`namespace` defaults to `husky`, `use_namespaced_tf` to true, and
`use_sim_time:=auto` selects simulation time. Set `use_sim_time:=false`
to override the clock. Relative Topics and
namespaced TF resolve under the selected namespace.

[fusion.yaml](config/fusion.yaml) is the shared ROS parameter file for Gazebo and MuJoCo.
Its `/**/lidar_fusion` selector applies the `ros__parameters` to the Fusion node.
Launch passes the file to ROS, followed by clock and explicit overrides.
The `ouster_topic`, `hokuyo_topic`, `output_topic` and `target_frame` arguments override
their YAML values when set. Timing keys remain
`sync_slop_sec=0.06`, `tf_timeout_sec=0.10` and `max_input_age_sec=0.5`. Former
names without `_sec` are rejected, including files containing both forms.

`config_file` must resolve to an existing file. It accepts absolute paths, `~`,
`package://package/relative-path` and paths relative to the Launch working
directory; blank, missing, directory and malformed URI inputs fail at startup.

After validation, the Node writes normalized Frames back to ROS and retains a
startup guard for its 13 Topics, Frames, timing, sync and watchdog settings.
Equal assignments are allowed; changed owned values require a restart. Native
ROS type/unset checks and Clock/TF-component policies remain in effect. No
dynamic consumer updates or per-Cloud parameter reloads are performed.

## Build and test

For a focused test with the Gazebo dependencies installed, start at the
repository root in a fresh Humble terminal.

```bash
cd ros2_ws
export HSKY_ENABLE_GAZEBO=1 HSKY_ENABLE_MUJOCO=0
colcon --log-base log/gazebo build --build-base build/gazebo --install-base install/gazebo \
  --symlink-install --packages-up-to hsky_lidar_fusion --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/gazebo/local_setup.bash
colcon --log-base log/gazebo test --build-base build/gazebo --install-base install/gazebo \
  --packages-select hsky_lidar_fusion
colcon --log-base log/gazebo test-result --test-result-base build/gazebo --verbose
```

See the [runtime architecture](../docs/architecture_and_pipeline.md),
[interactive source map](../docs/class_function_map.html) and
[historical validation](../docs/integration_validation.md).

When started by the sensor-processing composition, Fusion supplies the merged
topic to the downstream Obstacle Filter. The composition checks that Fusion's
`target_frame` matches the shared Robot Envelope. Both ROS nodes use the same
XYZ wire decoder, which accepts little- and big-endian `FLOAT32` XYZ fields.
