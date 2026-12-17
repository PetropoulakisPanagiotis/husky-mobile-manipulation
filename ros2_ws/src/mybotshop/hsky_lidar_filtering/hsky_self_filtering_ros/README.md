# hsky_self_filtering_ros

ROS nodes and adapters for robot-return removal from PointCloud2 and LaserScan.
The package also composes the independent Fusion and Obstacle Filtering nodes.
The simulator launch supplies the sensor topics and starts the filters.

## Launch

| Entry point | Scope |
|---|---|
| `self_filter.launch.py` | One sensor: select `sensor:=ouster` or `sensor:=hokuyo` |
| `lidar_filtering.launch.py` | Compose the sensor filters and, when enabled, Fusion plus Obstacle Filtering |

```bash
ros2 launch hsky_self_filtering_ros lidar_filtering.launch.py mode:=sim
ros2 launch hsky_self_filtering_ros self_filter.launch.py mode:=sim sensor:=ouster
ros2 launch hsky_self_filtering_ros self_filter.launch.py mode:=sim sensor:=hokuyo
```

Gazebo and MuJoCo pass the expanded URDF to the Ouster
filter through the `robot_description` Launch argument. RSP reads the same XML.
When launched separately without XML, the Ouster filter expands
`description_file` using the Gazebo model. Hokuyo loads its geometry from the shared Envelope.

When both sensor sources are enabled, `use_lidar_fusion` defaults to true
and starts Fusion and the Obstacle Filter together. For each local SelfFilter,
Fusion subscribes to its configured cloud output. If the local filter is
disabled, Fusion uses the corresponding external input from `fusion.yaml` or
`lidar_fusion_config`. The Obstacle Filter follows Fusion's merged output.
These shared Topic names accept absolute paths or relative names under
`namespace`, default `husky`. The composition can remap TF into that namespace.

| Executable / Node | Input | Public outputs |
|---|---|---|
| `pointcloud_self_filter_node` / `ouster_self_filter` | Ouster PointCloud2 | `sensors/lidar/ouster/points_self_filtered`, `sensors/lidar/ouster/points_downsampled` |
| `laserscan_self_filter_node` / `hokuyo_self_filter` | Hokuyo LaserScan | `sensors/lidar/hokuyo/scan_self_filtered`, `sensors/lidar/hokuyo/points_self_filtered` |

Ouster masks the preset-selected URDF Arm/Gripper and optional Wrist Camera
collisions. The SIM preset also compares each surviving near return with the
first visible surface along the sampled Gazebo ray, using the URDF visuals and
link transforms at the cloud stamp. RViz displays the padded collision shapes.
Hokuyo tests each beam endpoint
against the low `vehicle_envelope` box from `hsky_robot_envelope`. Its
`self_filter/hokuyo/attached_boxes` topic publishes an RViz `CUBE` with the
same center and dimensions as the filter body.

## Message contracts

Core returns one input-aligned `keep_mask`. The PointCloud Adapter copies full
original Records into the compact Self-Filtered Cloud, preserving fields,
order, source Frame and timestamp. Voxel I selects representatives from the
same Mask using original source XYZ and double-precision TF.

`downsampling.enabled=true` defaults to 5 cm / Min Points 2, retaining the first
Record of each qualifying cell. With the startup flag false,
`points_downsampled` equals `points_self_filtered` as a complete message.
SelfFilter remains active. With the default topic configuration, MOLA,
OctoMap and Fusion stay subscribed to `points_downsampled`.

The LaserScan Adapter preserves Beam indices and angle metadata; removed
Beams become `+inf` with zero intensity. Its projected cloud contains surviving
Beams, with optional Motion Compensation. Sensor nodes do not apply ROI,
Height or post-Fusion centroid Voxel II to either output.

Missing required Model/TF state suppresses public filtered outputs, including
startup frames. Timestamp/layout failures are dropped with Diagnostics; normal
publication resumes when inputs and transforms are usable.

## Configuration and implementation

Use [ouster_sim.yaml](config/ouster_sim.yaml) and
[hokuyo_sim.yaml](config/hokuyo_sim.yaml). The
[configuration guide](config/README.md) explains loading, Launch overrides,
file paths and the optional monitor; the [parameter reference](docs/parameters.md)
lists the supported groups. The Node configuration files in the source
group use native `/**/<node_name>: ros__parameters` YAML. Launch owns Node names,
ROS namespaces, remappings and clock choice. Fusion and Obstacle Filtering
own their settings in their respective packages. `post_fusion_cleanup_config` remains the
composition argument selecting the Obstacle preset.

Each sensor process owns a `SelfFilterNodeHost`, `ConfigManager` and one typed
Frontend. Host provides startup Model construction, TF and Diagnostics.
Frontends handle subscriptions/publication; their Adapters handle Record or
Beam conversion; Core executes the Mask. These are class roles within a
process, not additional filtering stages.

`ConfigManager` validates effective startup settings once, resolves Link
inheritance, normalizes Frames/enums and writes normalized values back to ROS.
Its retained callback rejects changed owned settings and allows equal values.
Restart after editing configuration. Clock and other components keep their
own policies. Core trusts this configuration and checks actual Model/frame
data. TF timeout uses nanosecond precision internally; the public parameter
remains `tf_timeout_sec`. Disabled stages do not validate unused numeric values.

## Build and test

For a focused test with the Gazebo dependencies installed, start at the
repository root in a fresh Humble terminal.

```bash
cd ros2_ws
export HSKY_ENABLE_GAZEBO=1 HSKY_ENABLE_MUJOCO=0
colcon --log-base log/gazebo build --build-base build/gazebo --install-base install/gazebo \
  --symlink-install --packages-up-to hsky_self_filtering_ros --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/gazebo/local_setup.bash
colcon --log-base log/gazebo test --build-base build/gazebo --install-base install/gazebo \
  --packages-select hsky_self_filtering_ros
colcon --log-base log/gazebo test-result --test-result-base build/gazebo --verbose
```

See the [runtime architecture](../docs/architecture_and_pipeline.md),
[interactive source map](../docs/class_function_map.html) and
[historical validation](../docs/integration_validation.md).
