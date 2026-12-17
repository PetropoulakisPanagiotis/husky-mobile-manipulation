# Self Filtering parameter reference

Production policy lives in [ouster_sim.yaml](../config/ouster_sim.yaml) and
[hokuyo_sim.yaml](../config/hokuyo_sim.yaml), selected by
`/**/ouster_self_filter` and `/**/hokuyo_self_filter`. The
[filter Launch](../launch/self_filter.launch.py) supplies those Node names and the
runtime/model inputs. This reference is not another loadable preset.

## Sources and precedence

The sensor Launch resolves **declared defaults → selected YAML →
Launch-generated parameters → ConfigManager normalization**. Its generated
parameter dictionary follows the YAML, so it overrides the same keys.
`filter_config` selects another YAML without changing this order.

| Launch choice | Effective parameters |
|---|---|
| `mode`, `use_sim_time` | `mode:=sim` is shared by Gazebo and MuJoCo. `auto` selects simulation time. Explicit `true` or `false` overrides that choice. |
| `max_input_age_sec` | `auto` uses the selected preset (0.5 s by default). A numeric launch value overrides it. |
| Ouster `point_type` | `auto` uses the selected preset (`xyz` by default). An explicit supported type overrides it. |
| Ouster `robot_description` | Expanded platform URDF. An empty value expands `description_file` using the standalone model options. The Ouster YAML selects Links and Padding. |
| Hokuyo `envelope_config_file` | Shared `filter_frame` and `attached_boxes.vehicle_envelope.*`, including its name-list entry |

`point_type` and input-age choices above are arguments of `self_filter.launch.py`.
Their default value of `auto` uses the sensor YAML. Explicit Launch values override it. Ouster's
`filter_frame` comes from its YAML or the Node default; its Launch branch does
not read or append the shared body Envelope.

Active Launch file inputs support absolute paths, `~`, package URIs and relative
paths from the launch CWD; all resolve to existing absolute files or fail with
argument/path context. Disabled consumers do not check unused files. Empty
`filter_config`, Envelope and optional XArm overrides preserve their documented
defaults. Required `config_file` inputs are not blank defaults. Native ROS
`--params-file` takes a filesystem path and does not resolve package URIs.

## Parameter groups

Only the selected message frontend's parameters are accepted. See
[ConfigManager](../src/common/config/config_manager.cpp) for the authoritative
schema and validation; the tables below describe responsibilities.

| Group | Parameters and purpose |
|---|---|
| Frame / timing | `filter_frame`, `tf_timeout_sec`, `max_input_age_sec`, `max_future_skew_sec`, `output_timeout_sec`: Mask Frame, TF wait, input-age/future limits and successful-output health. Zero maximum input age disables stale-input rejection. |
| Mask | `mask.mode=containment|intersection`, `invert`; intersection additionally uses `sensor_frame` and `min_sensor_dist`. |
| Model | `model.source=urdf|attached_box`, `robot_description`, `model.urdf.{auto_discover_collision_links,include_links,optional_include_links,exclude_links}`. |
| URDF expansion | `default_generic_*`, `default_box_*`, `default_cylinder_*`, plus `links.names` and corresponding `links.<name>.*` overrides. Unspecified leaves inherit defaults. |
| Exact Boxes | `attached_boxes.names` and `attached_boxes.<name>.{frame_id,min,max}`. Bounds are exact frame-local Min/Max arrays. |
| Markers | `publish_markers`, `marker_topic`. |
| PointCloud I/O | `input_topic`, `self_only_output_topic` (before Voxel), `output_topic` (Downsampled), `point_type`, `verbose`. |
| PointCloud visual surface check | `visual_surface.range_tolerance_m` selects the maximum radial error against the first visible URDF surface. Zero disables the check. `min_range_m` starts the ray at the sensor near clip. `cubemap_face_pixels` uses the rendering texel centre for Gazebo GPU LiDAR. Zero uses the reported beam direction. |
| Voxel I | `downsampling.enabled` (startup-only, default true), `downsampling.leaf_size`, `downsampling.min_points`: optional representative selection in the Filter Frame. |
| PointCloud internal layout | `keep_organized`, `zero_for_removed_points`: Core PCL-cloud controls, subject to the public output contract below. |
| LaserScan I/O | `input_topic`, `output_scan_topic`, `output_cloud_topic`. |
| LaserScan projection | `laser_geometry.motion_compensation_enabled`, `laser_geometry.fixed_frame`; enabled Motion Compensation requires a nonempty fixed Frame distinct from `filter_frame`. |

`model.urdf.*` selects which Links are filtered. **`links.names` selects which
Links have expansion overrides**; it does not add Links to the Mask. Per-Link
Scale/Padding belongs in the Ouster YAML. Production Ouster uses the selected
URDF Arm/Gripper and existing optional Wrist Camera Collision.

The SIM Ouster checks retained returns against the selected URDF visual geometry at
the cloud timestamp, before either output is encoded. The 5 cm tolerance is
measured along the ray. Arm and gripper meshes use 15 mm collision padding,
and the wrist camera uses 5 mm. RViz markers show those collision bodies.
When the centre ray misses near a silhouette, SIM checks four directions offset
by 1/32 texel on each face axis. Each candidate must match the first surface in
range. A closer centre hit takes precedence. The `visual_surface_points`
diagnostic counts the additional matches.
A return directly in front of the wrist can have the same measured range as
the wrist within the configured tolerance. The geometry check alone cannot
distinguish those two echoes. The SIM cubemap setting follows the first-pass
texture size for the Ouster scan in Fortress.
[Gazebo GPU LiDAR sampling](https://github.com/gazebosim/gz-rendering/blob/ignition-rendering6_6.7.0/ogre2/src/Ogre2GpuRays.cc).

Production Hokuyo uses `attached_box`. Launch calls `RobotEnvelope.bounds_3d("self_filter")`.
The X/Y margins expand the physical box on both sides. The bottom stays at
`bounds.zmin`. The signed Z offset sets the top to `bounds.zmax + margins.self_filter.z`.
The RViz `CUBE` uses this same collision body.
[Shared envelope configuration](../../../hsky_robot_envelope/config/robot_envelope.yaml).
An attached-box-only source requires a Box and rejects URDF-selection/expansion
overrides. Core also supports combining URDF and explicitly configured attached
Boxes; the ordinary Ouster Launch does not configure that combination.

## Output contracts

Core returns one internal `keep_mask`, aligned with the input points. It is
not a ROS parameter or Topic. Ouster copies complete original Records for the
Self-Filtered Cloud before Voxel; Voxel I uses the same Mask with original XYZ
and double TF to select representatives. It does not read the published Cloud.
With `downsampling.enabled=false`, SelfFilter still executes and
`points_downsampled` equals `points_self_filtered` in content, order, fields and
Header. The Topic and subscriptions stay the same; MOLA, OctoMap and Fusion all
receive this result. The flag does not control ROI, Height or Voxel II.

Both public Ouster outputs are compact (`height=1`), even when the internal
`keep_organized` or `zero_for_removed_points` setting changes.

Hokuyo uses the Mask to preserve Beam indexing and angles; rejected ranges are
`+inf`. Its normal Cloud uses the Pipeline's filtered points. Optional Motion
Compensation projects the Filtered Scan and leaves public Scan indexing intact.

## Configuration owned elsewhere

| Responsibility | Owner |
|---|---|
| Process selection, simulation defaults and clocks | Bringup profiles and the processing/filter Launch files |
| Shared static Envelope / Planning Footprint | `hsky_robot_envelope/config/robot_envelope.yaml` |
| Synchronization and time-aware TF/Fusion | [fusion.yaml](../../hsky_lidar_fusion/config/fusion.yaml) |
| Post-Fusion Envelope rejection, ROI / Height / Voxel II | [pointcloud_obstacle_filter.yaml](../../hsky_obstacle_filtering/config/pointcloud_obstacle_filter.yaml) |
| Optional terminal monitor | [config/tools/](../config/tools/) |

The Node configuration files use native ROS YAML with
`/**/<node_name>: ros__parameters`. Sensor, Fusion, Obstacle and monitor files
remain independently owned. Node names, ROS namespaces,
remappings and runtime clock selection belong to Launch; YAML contains actual
Node parameters. The shared Envelope remains a separate geometry definition.

Fusion passes its parameter file directly to ROS, then applies the explicit
Launch overrides. Its namespace defaults to `husky`, namespaced TF to true,
and clock to `auto` (simulation time). Empty `ouster_topic`, `hokuyo_topic`
and `output_topic` arguments leave the YAML values in effect.

The monitor's `namespace` parameter is the watched Topic prefix, independent
of its ROS Node namespace. Its wildcard Node selector permits a namespaced
monitor without changing that prefix.

`ConfigManager` validates effective settings, canonicalizes Frames/enums and
writes normalized values back to ROS. TF waits retain nanosecond precision.
Core trusts the validated configuration; data/model/TF checks remain at their
actual boundaries. Loaded filter parameters are startup settings: changed
values are rejected, equal assignments are allowed. Edit the input and restart
the Node to change policy. `use_sim_time` and parameters owned by other
components retain their own update policies.

Fusion, Obstacle and the optional topic-rate monitor also protect their own
loaded startup settings; none uses the sensor ConfigManager. Fusion writes
normalized Frames back to ROS before registering `freezeStartupParameters()`;
Obstacle retains an inline callback in its constructor; the monitor writes
normalized namespace/Topics back before retaining its local callback. Equal
assignments remain allowed.
