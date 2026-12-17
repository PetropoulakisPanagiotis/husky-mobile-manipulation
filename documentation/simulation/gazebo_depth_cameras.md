# Gazebo depth cameras

Gazebo depth / RGBD cameras have a known frame-convention issue. Gazebo
rendering sensors traditionally use **+X forward**, while ROS optical
camera frames use **+Z forward**. This can cause depth images /
`CameraInfo` and `PointCloud2` data to appear misaligned even when their
`frame_id` values are identical.

For RGBD cameras, the core problem is that images need the ROS
optical-frame convention, while point clouds may need a different
sensor/reference frame. Using one frame for both can therefore produce
inconsistent geometry.

## Relevant issues

-   [gz-sensors #488 --- Optical frame convention for rendering
    sensors](https://github.com/gazebosim/gz-sensors/issues/488)
-   [gz-sensors #545 --- RGBD PointCloud and depth data
    misalignment](https://github.com/gazebosim/gz-sensors/issues/545)

A related fix is being developed in **PR #628**, which adds a
`useRosConvention` option for RGBD point clouds.
