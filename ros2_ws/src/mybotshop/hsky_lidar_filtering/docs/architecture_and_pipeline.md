# LiDAR filtering and fusion architecture

Use the [interactive map](class_function_map.html) to follow each operation
into its classes, functions and source files.

## Package boundaries

| Package | Owns |
|---|---|
| `hsky_self_filtering_core` | Geometry queries, URDF/FrameAttachedBox Models, robot Mask, original-point Voxel I and sensor frame Pipeline |
| `hsky_self_filtering_ros` | PointCloud2/LaserScan adapters, two sensor processes and processing Launch |
| `hsky_lidar_fusion` | Synchronization, timestamp/TF checks and finite XYZ concatenation |
| `hsky_obstacle_filtering` | Envelope rejection, ROI/Height and centroid Voxel II |

The outer `hsky_lidar_filtering/` is a source group. Shared robot dimensions,
Margin and Footprints belong to `mybotshop/hsky_robot_envelope`, outside it.
Fusion and Obstacle Filtering are independent packages, not sensor Frontends.

## Runtime data flow

```text
Ouster raw → URDF collision mask → SIM visual surface check → keep_mask
                                                               ├→ Full Self-Filtered Cloud
                                                               └→ optional Voxel I → points_downsampled
                                                                                       ├→ MOLA
                                                                                       ├→ OctoMap
                                                                                       └→ Fusion
Hokuyo raw → shared Envelope Mask → Filtered LaserScan
                                 └→ projected PointCloud → Fusion
Fusion → Envelope rejection → ROI → Height → Voxel II → Obstacle Cloud
```

These are message-driven processes, not one synchronous step loop. Sensor
callbacks run on incoming messages; Fusion waits for an ApproximateTime pair.
MOLA/OctoMap continue consuming Ouster independently. The merged/Obstacle
branch does not replace their input. Navigation uses their localization/map
outputs; Collision Monitor may consume the final Obstacle Cloud when enabled.

### Public Topics

Names below omit the existing namespace, normally `husky`.

| Topic | Contract / consumer |
|---|---|
| `sensors/lidar/ouster/points_raw` | Driver/bridge PointCloud2 input |
| `sensors/lidar/ouster/points_self_filtered` | Complete selected original Records before Voxel I; inspection |
| `sensors/lidar/ouster/points_downsampled` | Voxel I result, or Full Cloud when disabled; MOLA, OctoMap and Fusion |
| `sensors/lidar/hokuyo/scan_raw` | Driver/bridge LaserScan input |
| `sensors/lidar/hokuyo/scan_self_filtered` | Original Beam indexing/angles; removed Beams are `+inf` |
| `sensors/lidar/hokuyo/points_self_filtered` | Surviving projected Beams; Fusion |
| `sensors/lidar/fused/points_merged` | Finite aligned XYZ in `base_footprint`; Obstacle Filtering |
| `sensors/lidar/fused/points_obstacles` | Final XYZ Obstacle Cloud; optional Collision Monitor |

### Processing contracts

- Ouster masks selected URDF Arm/Gripper and optional Wrist Camera collisions
  with the configured Link Scale/Padding. SIM rechecks surviving returns against
  the first visible URDF surface at the scan timestamp and the sampled cubemap
  direction. Core returns one input-aligned `keep_mask`.
- Full Cloud copies complete original Records selected by that Mask. Voxel I
  uses the same Mask and original source XYZ with double-precision TF; it
  retains the first original Record in each qualifying cell, in input order.
  Header, Frame and all fields survive; default leaf is 0.05 m, Min Points 2.
- `downsampling.enabled=false` skips only Voxel I. `points_downsampled` then
  equals the compact Full message. SelfFilter still runs and all three
  consumers keep the same Topic. The switch is startup-only and defaults true.
- Hokuyo uses the low vehicle box from the shared Envelope, preserving Beam indices and scan geometry.
  Removed Beams get `+inf` and zero intensity. Projection, including optional
  Motion Compensation, produces its cloud. No ROI/Height/Voxel cleanup changes
  the public scan or its per-sensor cloud.
- Fusion uses queue 10 / slop 0.06 s, rejects stale/future pairs, and aligns
  both inputs through `odom` to the newer timestamp in `base_footprint`.
  It concatenates finite XYZ without additional geometric filtering.
- Obstacle Filtering rejects the closed nominal shared Envelope, applies ROI and Height
  in one traversal, then centroid Voxel II. Defaults are ROI x `[-3,5]`, y
  `[-3,3]`, z `[-0.5,2.5]` m; Height `[0.10,2.00]` m; Voxel 0.05 m / Min 1.
  Successful output keeps Fusion's Header. The nominal body front is 0.50 m
  and the planning StopZone extends to 0.55 m, leaving the intervening region
  available to the collision source through Ouster. This Voxel is independent of Voxel I.

## Startup, Model and class roles

Each sensor process owns one `SelfFilterNodeHost`, `ConfigManager`, TF provider
and typed Frontend. Host builds the Model once; Frontend handles ROS I/O;
Adapter preserves Records/Beam provenance; `SelfFilterFramePipeline` executes
the Mask. These class roles are not extra processes or filtering stages.
URDF/Mesh resources load at startup; runtime TF updates existing Body poses.

`BoxShape` is a primitive, `OrientedBoxBody` a posed query object, and
`FrameAttachedBox` a frame-local Model specification. Robot Bounds/Margin come
only from `robot_envelope.yaml`. Launch passes Hokuyo the low vehicle box
with padded X/Y bounds and a top face at `bounds.zmax + margins.self_filter.z`.
The shared margin reference marker uses these bounds. The Hokuyo node draws
its own `CUBE` from the collision body it uses to filter beam endpoints.
Obstacle Filtering receives the full nominal bounds. The Hokuyo mask suppresses
near-body sensor returns before Fusion while the nominal post-Fusion check leaves
exterior points from Ouster available.
Core does not load another robot-specific Envelope definition.

## Configuration and validation boundaries

| Owner | Source |
|---|---|
| Sensor Mask, Padding, Voxel I and health | [ouster_sim.yaml](../hsky_self_filtering_ros/config/ouster_sim.yaml), [hokuyo_sim.yaml](../hsky_self_filtering_ros/config/hokuyo_sim.yaml) |
| Fusion topics, timing and watchdog | [fusion.yaml](../hsky_lidar_fusion/config/fusion.yaml) |
| Post-Fusion cleanup | [pointcloud_obstacle_filter.yaml](../hsky_obstacle_filtering/config/pointcloud_obstacle_filter.yaml) |
| Shared Bounds, Margin and Footprints | [robot_envelope.yaml](../../hsky_robot_envelope/config/robot_envelope.yaml) |
| Optional terminal monitor | [sensor configuration guide](../hsky_self_filtering_ros/config/README.md) |

The Node configuration files use native ROS parameter YAML:
`/**/<node_name>` selects the Node in any namespace and contains
`ros__parameters`. This includes the optional terminal monitor. Each
package retains its own parameters; there is no combined schema or shared
configuration framework. YAML contains actual Node parameters. Launch selects
ROS namespaces, Node names, remappings and the clock, then supplies
explicit parameter overrides after the file. Fusion's empty Topic arguments
preserve the YAML values. The shared Envelope file remains geometry data.

The monitor's `namespace` parameter means watched Topic prefix, independent
of its ROS Node namespace.

Sensor `ConfigManager` validates effective startup values, resolves inherited
Link settings, normalizes Frames/enums and writes them back to ROS. Core trusts
that configuration; data-dependent Model, TF, layout, Mask and capacity checks
remain at their actual boundaries. Sensor `tf_timeout_sec` uses nanoseconds
internally, with effective precision reflected in ROS. Disabled stages leave
unused numeric values unvalidated; necessary type/representation checks remain.

Sensor filters, Fusion, Obstacle Filtering and the topic-rate monitor retain
startup guards: equal assignments are allowed; changed owned values require
restart. Static ROS type/unset checks still apply. Clock, TF and Diagnostics
retain component policies. Fusion timing keys are `sync_slop_sec`, `tf_timeout_sec`
and `max_input_age_sec`; old unsuffixed keys fail explicitly without aliases.

Active Launch file inputs accept absolute, home-relative, CWD-relative and
`package://package/relative-path` forms and resolve to existing files. Disabled
consumers do not inspect unused inputs. Empty optional overrides retain package
defaults; required `config_file` inputs cannot be blank. Native `--params-file`
takes a filesystem path. See the [loading guide](../hsky_self_filtering_ros/config/README.md).

## Failure and composition policy

Missing required Model/TF state suppresses sensor filtered outputs until ready;
adapters return the failure reason and statistics without constructing a raw fallback message.
Timestamp/layout errors are dropped with Diagnostics. Fusion rejects unusable
pairs; Obstacle Filtering drops malformed/unexpected-frame clouds rather than
publishing raw fallback obstacles. Their health/watchdog checks send no commands.

`use_lidar_fusion` starts Fusion and Obstacle Filtering together by default if
both sensors are enabled. For each local SelfFilter, the composition reads the
selected sensor preset and connects its cloud output to Fusion. For a sensor
without a local filter, the composition reads its external input from the
selected Fusion preset. The Obstacle Filter input follows the Fusion output.
Use a shared relative or absolute topic name for these connections. Quote
ambiguous topic names such as `null` in YAML to make their string type explicit.
The composition also checks the shared Robot Envelope frame before launching
either process. Both nodes accept either XYZ byte order through the same wire decoder.
Sensor drivers/bridges remain the bringup's responsibility.
`post_fusion_cleanup_config` still selects the Obstacle preset. Controller,
EKF, Sensor Range and URDF settings are outside this filtering configuration.
See the [historical validation](integration_validation.md) for measured coverage.
