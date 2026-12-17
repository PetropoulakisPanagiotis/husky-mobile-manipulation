# Vendored source provenance and local changes

The checked-in source trees are the workspace's reproducible dependency snapshots. Do not replace them with moving upstream branches without reviewing local changes and revalidating the ROS 2 Humble build. The references below were compared by Git blob identity against the 2026-12-16 source snapshot. A reference is a comparison baseline, not a claim that the original import commit is known. Missing upstream files and nested dependencies must be reviewed before reconstructing a vendored tree.

| Component | Local declared version | Upstream comparison reference |
| --- | --- | --- |
| diff_drive_controller | 2.54.1 | [ros2_controllers 2.54.1](https://github.com/ros-controls/ros2_controllers/tree/65db73628ebac1948833f0fbdc60973c74d6cd0e) |
| octomap_mapping | 2.3.1 | [octomap_mapping 2.3.1](https://github.com/OctoMap/octomap_mapping/tree/f79da9a9a1fcdf82e72dab4df288d6cc27c6e163) |

## Differential-drive controller

Location: `ros2_ws/src/third_party/ros2_controllers_humble/diff_drive_controller/`.
The upstream Apache-2.0 license is retained verbatim; original file headers remain intact. Relative to the 2.54.1 reference, 13 tracked files match and four differ:

- `include/diff_drive_controller/odometry.hpp`
- `src/odometry.cpp`
- `src/diff_drive_controller.cpp`
- `src/diff_drive_controller_parameter.yaml`

The local changes include selectable `rolling_mean` and `time_window` wheel-twist estimation, a fixed-capacity timestamped wheel-travel history, parameter validation and reset/discontinuity handling. The pose integration is intended to remain unchanged by estimator selection. The configured window uses controller timestamps and is not an independent hardware feedback-rate measurement. Review the full source diff for other changes, and retain the modified-file notices required by Apache-2.0 section 4(b). No root NOTICE file was found at the compared upstream revision.

## OctoMap mapping

Location: `ros2_ws/src/autonomy/octomap_mapping-ros2/`.
The upstream 2.3.1 tree does not contain a standalone LICENSE. The included LICENSE consolidates the BSD-3-Clause copyright and terms found in the inspected server source headers; keep all per-file notices. Relative to 2.3.1, 19 tracked files match, five differ, and `octomap_server/DECAY.md` is added.

Modified files: `README.md`, `octomap_server/include/octomap_server/octomap_server.hpp`, `octomap_server/src/octomap_server.cpp`, `octomap_server/launch/octomap_mapping.launch.xml`, `octomap_server/params/default.yaml`.

The local opt-in occupied-voxel expiration extension returns stale observed cells to UNKNOWN rather than FREE. It is not a safety guarantee or a substitute for collision monitoring. See [DECAY.md](../ros2_ws/src/autonomy/octomap_mapping-ros2/octomap_server/DECAY.md).

## Robot models

The [vendor inventory](../ros2_ws/src/mybotshop/hsky_description/meshes/vendor/README.md)
records the source models, licenses and geometry changes for the chassis,
arm, gripper and camera. See also the [sensor model generators](../ros2_ws/src/mybotshop/hsky_description/meshes/accessories/sensors/README.md)
and [Café model credits](../ros2_ws/src/mybotshop/hsky_mujoco/worlds/cafe_assets/ATTRIBUTION.md).

## MOLA source stack

Location: [`ros2_ws/src/autonomy/mola/src/`](../ros2_ws/src/autonomy/mola/src/).
Seven upstream source trees are vendored as ordinary tracked directories;
their independent Git metadata was not retained. The parent Husky commit pins
the actual checked-in source files. Use the vendored stack for installation,
not the release tags below as a replacement set.

For MOLA tutorials, use the [upstream documentation](https://docs.mola-slam.org/latest/).
Some vendored Sphinx pages refer to figures or example files absent from
this checkout. The Husky project site publishes only `docs/`.

The optional [test datasets](https://github.com/MOLAorg/mola_test_datasets/tree/3d1d930219b8b1187a8d19a4cd70b85258d34308)
(version 0.5.0) are fetched separately following the
[build guide](../ros2_ws/src/autonomy/mola/mola_build.md#optional-test-datasets).
The table excludes the 45 previously bundled dataset files.

The following immutable references resolve the upstream release tags matching
the declared local package versions. The comparison uses Git blob identity in the
2026-12-16 snapshot.

| Repository | Declared version | Upstream release reference | Identical | Differing | Additional | Absent upstream files |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| mola | 3.1.1 | [`b762a929`](https://github.com/MOLAorg/mola/tree/b762a9299d2897e979e4b769b9cc94ef3e5b422e) | 432 | 5 | 0 | 12 |
| mola_common | 0.6.1 | [`d25cf0b4`](https://github.com/MOLAorg/mola_common/tree/d25cf0b4950c47039234586d6dd3e15e6d6f0be0) | 10 | 1 | 0 | 0 |
| mola_imu_preintegration | 1.17.1 | [`a9c7e337`](https://github.com/MOLAorg/mola_imu_preintegration/tree/a9c7e337f368fe3ac07d96c128c5d50ab68de684) | 26 | 9 | 9 | 1 |
| mola_lidar_odometry | 3.1.0 | [`87fc986a`](https://github.com/MOLAorg/mola_lidar_odometry/tree/87fc986a58684c3546d108c9232d35d963f27fb1) | 83 | 31 | 5 | 4 |
| mola_sm_loop_closure | 1.2.2 | [`cc6f30fd`](https://github.com/MOLAorg/mola_sm_loop_closure/tree/cc6f30fdc2acb98315c0a10048d2fd40ccc55011) | 33 | 12 | 1 | 1 |
| mola_state_estimation | 2.4.2 | [`c59a3de2`](https://github.com/MOLAorg/mola_state_estimation/tree/c59a3de2cfb4b15985fbe5bce37970e5c465086e) | 91 | 24 | 23 | 2 |
| mp2p_icp | 2.12.0 | [`1846bb47`](https://github.com/MOLAorg/mp2p_icp/tree/1846bb47ad968681c3fcd0afab538f5f5559cf51) | 374 | 44 | 11 | 7 |
| Total | | | 1,049 | 126 | 49 | 27 |

Identical/differing refer to matching paths and equal/unequal blob hashes;
additional means a tracked path not in the reference; absent means an upstream
blob path not in Husky. Nested gitlinks and their contents are excluded from
these counts. Release references are not proven historical import commits.
Differences may include upstream development after the tags or workspace-local
changes; this comparison does not establish their authorship. Several affected
areas are LiDAR–IMU scan synchronization, map-frame releveling, gravity/IMU
preintegration, state estimation, ICP and metric-map build configuration.

Since the comparison above, the Husky workspace has dropped the M2DGR GPS
fixture and its CLI test from `mola_georeferencing`. The five C++ unit tests
remain enabled.

The workspace also omits the Bunny and Happy Buddha point clouds from
`mp2p_icp_core/demos`. The fixture-dependent ICP solver cases and range
reprojection test were removed. The [inline YAML pipeline test](../ros2_ws/src/autonomy/mola/src/mp2p_icp/mp2p_icp_core/tests/test-mp2p_icp_algos.cpp)
remains enabled. The optional MOLA dataset checkout is independent of this change.

### Nested sources and optional features

Counts refer to the comparison snapshot above.

| Source location (relative to MOLA `src/`) | Tracked files | Status |
| --- | ---: | --- |
| `mola/mola_metric_maps/3rdparty/robin-map` | 20 | Vendored |
| `mola/mola_viz_imgui/3rdparty/imgui` | 221 | Vendored |
| `mola/mola_viz_imgui/3rdparty/implot` | 18 | Vendored |
| `mp2p_icp/mp2p_icp_core/3rdparty/robin-map` | 20 | Vendored |
| `mola_sm_loop_closure/third_party/kiss-matcher` | 0 | Optional; absent |
| `mola_sm_loop_closure/third_party/robin` | 0 | Optional; absent |

The retained upstream `.gitmodules` files are provenance, not active Husky
submodule registrations for these vendored trees. The nested files are pinned
by the parent Husky commit; their exact upstream gitlink matches have not been
established. `mola_sm_loop_closure/CMakeLists.txt` guards the optional
`MOLA_HAS_KISS_MATCHER` feature on the presence of KISS-Matcher and ROBIN.
The current snapshot leaves this feature disabled. Preserve the required
robin-map sources and the existing nanoflann/MRPT compatibility policy.

### Package and file license discrepancies

[MOLA’s package summary](https://github.com/MOLAorg/mola/commit/e1e33e1fbf99f5de0b5eb54bb7d0192370f9e7cf)
agrees with the BSD-3-Clause manifests and licenses for these four packages.
The [3.1.1 sources](https://github.com/MOLAorg/mola/tree/b762a9299d2897e979e4b769b9cc94ef3e5b422e)
also carry GPLv3 headers. These remain unchanged. The package summary alone
does not resolve the file-level discrepancy.

- [mola_bridge_ros2/src/BridgeROS2.cpp](../ros2_ws/src/autonomy/mola/src/mola/mola_bridge_ros2/src/BridgeROS2.cpp)
- [mola_yaml/src/yaml_helpers.cpp](../ros2_ws/src/autonomy/mola/src/mola/mola_yaml/src/yaml_helpers.cpp)
- [mola_traj_tools/src/traj_rebase.cpp](../ros2_ws/src/autonomy/mola/src/mola/mola_traj_tools/src/traj_rebase.cpp)
- [mola_demos/CMakeLists.txt](../ros2_ws/src/autonomy/mola/src/mola/mola_demos/CMakeLists.txt)

### Changes after the comparison

The initial Husky release snapshot of 2026-12-16 includes the M2DGR, Bunny
and Happy Buddha fixture removals described above. On 2026-12-17, the Husky
project updated the live IMU callback to preserve ROS measurement time with
the [pinned bridge](../ros2_ws/src/autonomy/mola/mola_build.md). It also added
[font notices](../ros2_ws/src/autonomy/mola/src/mola/mola_viz_imgui/3rdparty/imgui/misc/fonts/NOTICE.md)
and install rules for the ImGui backend, differential-drive controller,
OctoMap server and keyboard teleoperation licenses. The historical comparison
counts above predate these changes.

On 2026-12-17, the Husky project replaced the commented Velodyne address
with a placeholder and moved the three odometry reference trajectories to
the [optional test setup](../ros2_ws/src/autonomy/mola/mola_build.md#optional-test-datasets).

The Husky documentation also corrects the vendored MOLA guide and CLA
links, identifies the MOLA metapackage and includes the [documentation
template notices](../THIRD_PARTY_NOTICES.md#package-and-source-notices).

### Licensing and reproducibility

Credit José Luis Blanco-Claraco and the MOLA and mp2p_icp contributors. Retain the
component-specific GPL-3.0 and BSD-3-Clause terms, per-file notices, nested
library licenses, and applicable corresponding source. Dataset-specific terms
are listed in [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md); in particular,
KITTI and MulRan have noncommercial restrictions. Do not treat the whole stack
or its test data as MIT-licensed.

Use the [MOLA build guide](../ros2_ws/src/autonomy/mola/mola_build.md) for the
vendored installation. Record the parent Husky commit and installed MRPT,
GTSAM and nanoflann versions, then validate a clean Humble build and the dependent
navigation stack. This source comparison is not a clean-build or runtime test.

## Maintenance

For each future vendor update, record the old/new upstream references and parent Husky commit, preserve license and copyright notices, document local patches, and validate the affected backend. Binary distributions must also include applicable license and notice material. This is a source-provenance record, not a complete license clearance or runtime validation report.
