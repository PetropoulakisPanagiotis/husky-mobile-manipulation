# hsky_obstacle_filtering

Independent post-Fusion obstacle filtering. This package owns its algorithms,
Pipeline, PointCloud2 Node, configuration and Launch; it does not depend on
the sensor Host/Frontend machinery or URDF loading. Its ROS executable uses
the same header-only XYZ wire decoder as Fusion. The filtering pipeline and its
standalone launch do not need a Fusion process.

## Runtime contract

```text
PointCloud2 already aligned to filter_frame
    → layout/frame checks and XYZ decode
    → nominal Envelope rejection → ROI → Height → centroid Voxel II
    → PointCloud2 retaining the input Header
```

The executable is `pointcloud_obstacle_filter_node`; its Node name is
`pointcloud_obstacle_filter`. Default input/output Topics are
`sensors/lidar/fused/points_merged` and
`sensors/lidar/fused/points_obstacles`. The default Frame is `base_footprint`.
This package does no synchronization or TF alignment.

The pipeline rejects the closed nominal bounds from the shared Envelope,
then applies ROI and Height in the same traversal before centroid Voxel II.
The default nominal front is 0.50 m, leaving points further forward available
to the 0.55 m StopZone front. Production defaults:
ROI x `[-3,5]`, y `[-3,3]`, z `[-0.5,2.5]` m; Height `[0.10,2.00]` m;
Voxel leaf 0.05 m / Min Points 1. Invalid layouts, unexpected Frames and
processing failures do not publish an unfiltered fallback Obstacle Cloud.

## Launch and configuration

```bash
ros2 launch hsky_obstacle_filtering pointcloud_obstacle_filter.launch.py namespace:=husky use_sim_time:=true
```

Launch accepts `namespace`, `use_sim_time`, `config_file`,
`robot_envelope_config`, and optional `input_topic` and `output_topic`
overrides. The Launch loads `hsky_robot_envelope` and injects
`filter_frame`, `envelope.min` and `envelope.max`; dimensions are not duplicated
in [pointcloud_obstacle_filter.yaml](config/pointcloud_obstacle_filter.yaml), shared by both simulators.
The native ROS YAML selects `/**/pointcloud_obstacle_filter` and contains
`ros__parameters`, following the same format as the other Node
configuration files in this source group. Launch supplies the ROS namespace,
Node name, clock and shared Envelope overrides; YAML contains Node parameters.

Active file inputs accept absolute paths, `~`, `package://package/relative-path`
and paths relative to the Launch working directory. They must resolve to files;
`config_file` cannot be blank. Empty `robot_envelope_config` uses the shared
package default. Disabled composition branches ignore unused paths.

The composition starts this node and Fusion by default if both sensors are
enabled. `use_lidar_fusion` controls both. The `post_fusion_cleanup_config`
argument forwards this node’s `config_file`.
The composed `obstacle_cloud_topic` override selects this Node's output and
can be passed as the same argument to Navigation.

The Node retains a startup guard for its Topics, Frame, Envelope and cleanup
settings. Changed values are rejected; equal assignments are allowed. Restart
to apply configuration changes. Clock/component parameters keep their policies.
Algorithm configuration entries validate numerical constraints; ROS boundaries
check array sizes, signed conversions and message layouts. Disabled ROI,
Height and Voxel stages do not validate unused numeric settings.

## Source and reuse

- [obstacle_filter_pipeline.h](include/hsky_obstacle_filtering/obstacle_filter_pipeline.h)
  and [obstacle_filter_pipeline.cpp](src/obstacle_filter_pipeline.cpp) define
  the execution order.
- `include/hsky_obstacle_filtering/algorithms/` contains `roi_height_filter.h`
  and `centroid_voxel_downsampler.h`.
- [pointcloud_obstacle_filter_node.cpp](src/pointcloud_obstacle_filter_node.cpp)
  contains the private Node, message conversion and `main()`.

```cmake
find_package(hsky_obstacle_filtering REQUIRED)
target_link_libraries(my_target PRIVATE hsky_obstacle_filtering::pipeline)
```

The exported library uses namespace `hsky_obstacle_filtering` and contains no
ROS message adapter. The current executable accepts PointCloud2; another input
type would need a corresponding adapter.

For a focused test with the Gazebo dependencies installed, start at the
repository root in a fresh Humble terminal.

```bash
cd ros2_ws
export HSKY_ENABLE_GAZEBO=1 HSKY_ENABLE_MUJOCO=0
colcon --log-base log/gazebo build --build-base build/gazebo --install-base install/gazebo \
  --symlink-install --packages-up-to hsky_obstacle_filtering --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/gazebo/local_setup.bash
colcon --log-base log/gazebo test --build-base build/gazebo --install-base install/gazebo \
  --packages-select hsky_obstacle_filtering
colcon --log-base log/gazebo test-result --test-result-base build/gazebo --verbose
```

See the [full processing contract](../docs/architecture_and_pipeline.md) and
[interactive source map](../docs/class_function_map.html).

The sensor-processing composition supplies `input_topic` from the effective
Fusion output. Standalone launch uses the configured input topic unless it is
explicitly overridden. The Node checks both resolved topic names after remapping
before creating either endpoint. Input `FLOAT32` XYZ fields are decoded in the
message's declared byte order.
