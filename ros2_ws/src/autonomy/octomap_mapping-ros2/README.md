octomap_mapping ![CI](https://github.com/OctoMap/octomap_mapping/workflows/CI/badge.svg)
===============

ROS stack for mapping with OctoMap, contains the `octomap_server` package.

The main branch for ROS1 Kinetic, Melodic, and Noetic is `kinetic-devel`.

The main branch for ROS2 Foxy and newer is `ros2`.

### Usage

#### Save octomap

```
ros2 run octomap_server octomap_saver_node --ros-args -p octomap_path:=(path for saving octomap)
```
Note: The extension of octomap path should be `.bt` or `.ot`

### Occupied-voxel timeout (optional)

An opt-in `decay.enabled` / `decay.timeout_sec` extension is documented in
[`octomap_server/DECAY.md`](octomap_server/DECAY.md). It deletes stale
scan-observed occupied cells to UNKNOWN, and is **off by default**. It is
not a substitute for independent obstacle safety or a permanent map.
