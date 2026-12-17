# hsky_robot_envelope

This shared ROS package lives directly under `src/mybotshop`, alongside the
self-filter stack and LiDAR fusion package. Navigation and sensor processing
depend on it independently.

`config/robot_envelope.yaml` defines the shared static physical envelope and the
separate sensor and planning margins. The Hokuyo box extends the physical X/Y
bounds by the self-filter margin on each side. Its lower face is at `bounds.zmin`.
Its upper face is at `bounds.zmax + margins.self_filter.z`. A negative offset
lowers that face. For example, an offset of −0.90 m from a 1.31 m top gives 0.41 m.
The `robot_envelope/bounding_box_margin` reference marker uses these same bounds.
Post-fusion filtering uses the full nominal bounds. Ouster uses URDF collision
geometry. The planning footprint extends past the nominal body so
the StopZone can observe exterior Ouster returns in that region. The Python API is
`from hsky_robot_envelope import load_envelope`; consumers receive ordinary
launch-time parameters and do not depend on a running publisher.

`robot_envelope.launch.py` publishes the nominal, padded, and planning
visualizations. Its arguments are `mode`, `namespace`, `config_file`, and
`use_sim_time`. It reads the geometry and visualization settings together.
The publisher and Navigation's Collision Monitor read the planning footprint
topic from `load_envelope(...).planning_footprint_topic`. The default is
`robot_envelope/footprint_planning`, and the published polygon uses the
configured relative frame `base_footprint`.

`config_file` accepts absolute paths, `~`, `package://package/relative-path`,
and paths relative to the launch working directory. The publisher's geometry,
topic, color and rate parameters are read-only after startup. To change them,
select or edit the shared YAML and restart the launch.

The loader returns `RobotEnvelope`, with `Bounds3D` values and a
`footprint_rectangle()` method returning `FootprintRectangle`. These names
describe the shared robot envelope and its projections, rather than the Core
package's generic geometric shapes.

The static envelope supplements the articulated robot's URDF model. It does not
replace the arm geometry or its joint-dependent transforms.

This package owns the robot-specific dimensions and derived footprints. The
separate Geometry module in `hsky_self_filtering_core` supplies shape containment,
ray intersections, and geometry expansion. The Hokuyo self-filter model builds
its box from `RobotEnvelope.bounds_3d("self_filter")` and publishes its collision
body as an RViz `CUBE` on `self_filter/hokuyo/attached_boxes`.
