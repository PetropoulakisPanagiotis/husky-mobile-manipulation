# hsky_self_filtering_core

Robot self-filtering, original-point downsampling and the sensor frame pipeline.
This library creates no ROS nodes. The sibling
[hsky_self_filtering_ros](../hsky_self_filtering_ros/README.md) package handles
ROS messages and publication.

## Source layout and entry points

Headers live below `include/hsky_self_filtering_core/`; concrete implementations
and tests mirror the same responsibilities under `src/` and `test/`.

| Directory | Responsibility | Reading entry |
|---|---|---|
| `geometry/` | Shape, posed Body, expansion and geometric queries | `shape.h`, `body.h` |
| `model/` | URDF collision bodies, posed visual meshes and frame-local boxes | `collision_body.h`, `visual_ray_model.h` |
| `algorithms/` | Robot Mask and original-point Voxel I | `mask_filter.h`, `first_point_voxel_downsampler.h` |
| `pipeline/` | Per-frame Model/TF/Mask execution | `self_filter_frame_pipeline.h` |

`SelfFilterFramePipeline<PointT>::processFrame()` returns one `keep_mask`
aligned with the original input. The ROS Adapter copies complete selected
Records for the Full Cloud. `FirstPointVoxelDownsampler::selectMask()` uses
the same Mask, original source XYZ and double-precision source-to-filter TF
to select the first Record in each qualifying cell. It does not read the
published Full Cloud. The Adapter's startup `downsampling.enabled` switch can
skip Voxel I while retaining the robot Mask. Hokuyo uses this Mask to retain
its original Beam mapping.

## Model and Envelope ownership

URDF collision Shapes are loaded once at startup. Each `CollisionBody` retains
its parent Frame, Collision Origin and Body. Per-frame TF updates Body poses
and query bounds. The optional `VisualRayModel` loads the selected URDF visuals
once and builds a triangle BVH for each mesh. In SIM, `MaskFilter` uses the
pose at the cloud stamp to compare retained returns to the first visible surface
along the sampled ray before building the final mask.

`BoxShape` is a primitive; `OrientedBoxBody` is a posed query object;
`FrameAttachedBox` is a frame-local Model specification. None defines a second
set of robot dimensions. Shared static Bounds and Margin come from
`hsky_robot_envelope` and are injected numerically for Hokuyo. Those exact
boxes already include Margin and do not receive Arm Padding again. Production
Ouster uses its selected URDF Arm/Gripper and optional Wrist Camera collisions.

## Configuration contract

The ROS `ConfigManager` validates and normalizes startup settings before Core
receives them. Direct C++ callers must provide equally valid configuration.
Core retains checks that depend on actual Model/frame data: resource content,
required TF, finite coordinates, Mask lengths and index/capacity limits.

ROI/Height and centroid Voxel II belong to the independent
[hsky_obstacle_filtering](../hsky_obstacle_filtering/README.md) package.
Core neither includes that package nor reads robot-specific Envelope YAML.

## Build and reuse

```cmake
find_package(hsky_self_filtering_core REQUIRED)
target_link_libraries(my_filter PRIVATE hsky_self_filtering_core::pipeline)
```

The exported targets are `hsky_self_filtering_core::geometry`, `::model` and
`::pipeline`. Existing C++ namespaces remain `robot_self_filter_geometry`,
`robot_self_filter_model` and `robot_self_filter_pipeline`.

For a focused test, start at the repository root in a fresh Humble terminal
with the Gazebo dependencies installed.

```bash
cd ros2_ws
export HSKY_ENABLE_GAZEBO=1 HSKY_ENABLE_MUJOCO=0
colcon --log-base log/gazebo build --build-base build/gazebo --install-base install/gazebo \
  --symlink-install --packages-up-to hsky_self_filtering_core \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DBUILD_TESTING=ON
source install/gazebo/local_setup.bash
colcon --log-base log/gazebo test --build-base build/gazebo --install-base install/gazebo \
  --packages-select hsky_self_filtering_core
colcon --log-base log/gazebo test-result --test-result-base build/gazebo/hsky_self_filtering_core --verbose
```

`BUILD_TESTING` also provides `benchmark_self_filter` and `mesh_scale_sanity`.
See the [runtime architecture](../docs/architecture_and_pipeline.md) and
[interactive source map](../docs/class_function_map.html).
