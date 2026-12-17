# HSKY LiDAR filtering

Four independent ROS packages share this source directory:

| Package | Responsibility |
|---|---|
| [hsky_self_filtering_core](hsky_self_filtering_core/README.md) | Robot geometry masks, original-point Voxel I and the sensor frame pipeline |
| [hsky_self_filtering_ros](hsky_self_filtering_ros/README.md) | PointCloud2/LaserScan adapters, sensor nodes and processing Launch |
| [hsky_lidar_fusion](hsky_lidar_fusion/README.md) | Synchronization, timestamp checks, TF alignment and finite XYZ concatenation |
| [hsky_obstacle_filtering](hsky_obstacle_filtering/README.md) | Post-Fusion Envelope rejection, ROI, Height and centroid Voxel II |

The outer directory is a source grouping, not a ROS package. Shared robot
Bounds, Margin and Footprints belong to `mybotshop/hsky_robot_envelope`, outside
this group. Fusion and Obstacle Filtering remain independently usable packages.

## Start the processing chain

Gazebo and MuJoCo already start filtering for enabled LiDAR sensors. To run
the filters separately, source the workspace and provide the raw sensor topics,
clock and TF. Avoid duplicate publishers by running only one filtering chain.

```bash
ros2 launch hsky_self_filtering_ros lidar_filtering.launch.py mode:=sim
```

Fusion and its downstream Obstacle Filter are enabled by default when both sensors are present.
The `use_lidar_fusion` switch controls both processes. The composition uses
the cloud output topic of each local filter, or the corresponding external
input topic in the Fusion preset. Set the same `obstacle_cloud_topic` in the
platform or filtering launch and in Navigation for a custom shared output.
This override takes precedence over the selected Obstacle YAML. If changing
only the YAML, pass the same `post_fusion_cleanup_config` to both launches.
Individual sensor filters can also run separately:

```bash
ros2 launch hsky_self_filtering_ros self_filter.launch.py mode:=sim sensor:=ouster
ros2 launch hsky_self_filtering_ros self_filter.launch.py mode:=sim sensor:=hokuyo
```

```text
Ouster → selected URDF Mask → Self-Filtered Cloud
                            └→ optional Voxel I → MOLA / OctoMap / Fusion
Hokuyo → padded local Envelope Mask → Filtered LaserScan
                              └→ projected PointCloud → Fusion
Fusion → nominal Envelope rejection → ROI → Height → Voxel II → Obstacle Cloud
```

Voxel I defaults to 5 cm / Min Points 2 and selects the first original Record.
Setting `downsampling.enabled=false` in
[ouster_sim.yaml](hsky_self_filtering_ros/config/ouster_sim.yaml) keeps SelfFilter
active and makes `points_downsampled` equal the complete Self-Filtered Cloud.
MOLA, OctoMap and Fusion retain the same input Topic. Post-Fusion Voxel II is
independent: 5 cm / Min Points 1, using XYZ centroids.

## Read the implementation

- [Architecture and runtime contracts](docs/architecture_and_pipeline.md):
  Topics, processing order, configuration owners and failure behavior.
- [Interactive class/function map](docs/class_function_map.html): runtime flow
  and the corresponding processes, classes, calls and source files.
- [Historical integration validation](docs/integration_validation.md): automated
  checks, installed-node probes and matched Feature Navigation measurements.

Open the map in an external browser from this directory:

```bash
xdg-open "$(realpath docs/class_function_map.html)"
```

Run `python3 docs/build_class_function_map.py` to regenerate the map data.
Generated diagram exports go to `docs/local/exports/`.
The [sensor configuration guide](hsky_self_filtering_ros/config/README.md)
contains the loading rules and optional terminal-monitor command.

## Configuration boundaries

Each package owns its own configuration. The Node YAML files use native
ROS selectors `/**/<node_name>` with `ros__parameters`. YAML contains actual
Node parameters; Launch supplies Node names, ROS namespaces, remappings and
runtime clock selection. The monitor's `namespace` parameter instead names the
watched Topic prefix. See the [configuration guide](hsky_self_filtering_ros/config/README.md)
for selectors, overrides and optional tools.

Active Launch file inputs accept absolute paths, `~`,
`package://package/relative-path` and paths relative to the
Launch working directory; they must resolve to existing files. Disabled
consumers leave unused inputs alone. Native ROS `--params-file` requires a
filesystem path.

Owned settings remain fixed until restart. Changed values are rejected, equal
assignments are allowed, and normalized values are reflected in ROS. Clock,
TF and Diagnostics keep their component policies.

## Build and test

For a focused build with the [Gazebo dependencies](../../../../documentation/installation_scripts/README.md)
installed, start in a fresh Humble shell at the repository root.

```bash
cd ros2_ws
export HSKY_ENABLE_GAZEBO=1 HSKY_ENABLE_MUJOCO=0
colcon --log-base log/gazebo build --build-base build/gazebo --install-base install/gazebo \
  --symlink-install --packages-up-to hsky_self_filtering_ros \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/gazebo/local_setup.bash
colcon --log-base log/gazebo test --build-base build/gazebo --install-base install/gazebo \
  --packages-select hsky_self_filtering_core hsky_self_filtering_ros hsky_lidar_fusion hsky_obstacle_filtering
colcon --log-base log/gazebo test-result --test-result-base build/gazebo --verbose
```

For Navigation, follow the [autonomy build instructions](../../autonomy/navigation_demo/navigation_demo_build.md).
