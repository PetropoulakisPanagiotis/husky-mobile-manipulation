# Sensor configuration

Gazebo's launch profile and MuJoCo's filtering launch use the following defaults.
Each path selects a native ROS parameter file in the module that consumes it.

| Module | Simulation preset | Node name |
|---|---|---|
| Ouster SelfFilter | [ouster_sim.yaml](ouster_sim.yaml) | `ouster_self_filter` |
| Hokuyo SelfFilter | [hokuyo_sim.yaml](hokuyo_sim.yaml) | `hokuyo_self_filter` |
| LiDAR Fusion | [fusion.yaml](../../hsky_lidar_fusion/config/fusion.yaml) | `lidar_fusion` |
| Obstacle Filter | [pointcloud_obstacle_filter.yaml](../../hsky_obstacle_filtering/config/pointcloud_obstacle_filter.yaml) | `pointcloud_obstacle_filter` |

All four nodes use `/**/<node_name>` with `ros__parameters` so the same file works
in any robot namespace. The Ouster preset selects `xyz`. Both SelfFilters reject
inputs older than 0.5 seconds by default. Launch selects the clock and TF remapping.
Hokuyo and Obstacle Filter receive their bounds from
`hsky_robot_envelope/config/robot_envelope.yaml`. Ouster masks the configured URDF
links. For a robot without the arm, the simulator launches select
[ouster_sim_base_only.yaml](ouster_sim_base_only.yaml).

For a standalone sensor filter, a nonempty `filter_config` selects a custom
sensor file. A custom file that omits the point type or maximum input age
inherits those values from the simulation preset. Explicit launch arguments
for either parameter override the sensor YAML. Standalone Fusion and Obstacle
Filter launches accept `config_file` to select a different preset.

The Ouster parameter `downsampling.enabled` controls Voxel I. Disabling it
publishes the full self-filtered records on `points_downsampled`. Fusion,
MOLA and OctoMap keep their existing subscriptions. Voxel II belongs to
the Obstacle Filter. See the [parameter reference](../docs/parameters.md)
for filter settings and startup behavior.

## File paths

Launch file arguments accept absolute paths, `~`, `package://package/relative-path`
and relative paths from the launch CWD. Active files are resolved to existing
absolute paths; missing files, directories, unknown packages and malformed URIs
stop startup. Disabled consumers do not validate unused inputs. Empty sensor
`filter_config` and Envelope overrides retain their documented package defaults;
Fusion/Obstacle `config_file` is required and cannot be blank.

Fusion, Obstacle and the monitor retain startup settings using their own Node
callbacks, as the sensor ConfigManager does for sensor policy. Changed owned
values are rejected, equal values are allowed; clock/component parameters keep
their own policies. Native ROS `--params-file` is a filesystem path rather than
a package-URI Launch argument. The monitor command below uses its installed
absolute configuration path.

## Optional terminal monitor

The monitor's parameter named `namespace` is the prefix of the watched Topics,
not the ROS namespace of the monitor Node. Its `/**/topic_rate_monitor` selector
works when the monitor is launched in another ROS namespace.

```bash
ros2 run hsky_self_filtering_ros topic_rate_monitor.py --ros-args --params-file "$(ros2 pkg prefix --share hsky_self_filtering_ros)/config/tools/topic_rate_monitor.yaml"
```
