# MOLA — Source Installation for Husky

Source installation of MOLA for ROS 2 Humble on Ubuntu 22.04. The independent workspace is `ros2_ws/src/autonomy/mola`, not the main platform or `navigation_demo` workspace. Leave the existing `COLCON_IGNORE` files unchanged.

## First installation (once)

Install the [common ROS prerequisites](../../../../documentation/installation_scripts/README.md)
and Git first. Start in the repository root with a [clean Humble shell](../../../../documentation/scripts/README.md#workspace-environment).
Use a separate Jammy environment if the machine already runs another MRPT or MOLA stack.
The [build script](../../../../documentation/installation_scripts/build_mola.sh)
uses sudo for APT and rosdep dependencies. It leaves existing checkouts and system package holds alone.

```bash
bash documentation/installation_scripts/build_mola.sh --install-deps
```

This command installs the dependencies **and builds the overlay**. The version
pair below was checked against upstream manifests and CMake targets. A clean
Humble build and a simulation smoke test are still required for release validation.

The default LiDAR odometry build checks for updates over HTTP at startup
when the last check was at least 24 hours ago. For an offline runtime, add
`-DENABLE_ONLINE_VERSION_CHECK=OFF` to the build script’s `--cmake-args`
and rebuild. This controls the update request independently of ROS discovery.

| Dependency | Pinned input | Reason |
| --- | --- | --- |
| [MRPT 2 ROS packages](https://github.com/MRPT/mrpt_ros/tree/9acf68fb9944ccdce61358db32f9f45b618c872a) | `2.15.21-2jammy` plus each package's build timestamp | Satisfies `mola_kernel` (2.15.0 minimum) and `mp2p_icp_core` (2.15.4 minimum). The legacy wrapper is [end-of-life](https://index.ros.org/p/mrpt_libmaps/). |
| [mrpt_libros_bridge 3.5.3](https://github.com/MRPT/mrpt_ros_bridge/blob/03e471b0be74aebfb6761c254e94e8c5fbfe00fe/ros2bridge/package.xml) | `03e471b0be74aebfb6761c254e94e8c5fbfe00fe` | Uses `mrpt_libmaps` and `mrpt_libobs` and exports the `mrpt::ros2bridge` target. [Bridge 4.x](https://github.com/MRPT/mrpt_ros_bridge/blob/4ed83723883aee25b79e4d176961f3d386787eaa/ros2bridge/package.xml) requires MRPT 3. |

The script selects exact available Debian versions for all ten MRPT libraries,
then checks the installed versions on every run. Only the `ros2bridge/` package
of the separate, ignored `mrpt_ros_bridge/` checkout enters the build.
Keep the checkout clean. The Husky [live IMU callback](src/mola/mola_bridge_ros2/src/BridgeROS2.cpp)
copies the sensor timestamp because the [3.5.3 converter](https://github.com/MRPT/mrpt_ros_bridge/blob/03e471b0be74aebfb6761c254e94e8c5fbfe00fe/ros2bridge/src/imu.cpp)
leaves the observation creation time in place.

Do not install an unversioned `ros-humble-mrpt-libros-bridge`, Ubuntu's
`libmrpt-dev` or a second MRPT source tree for this overlay. The script skips
the pinned dependencies in rosdep and excludes four optional offline CLI readers
(KITTI, KITTI-360, MulRan and Paris-Luco). Those appear in the
[odometry manifest](src/mola_lidar_odometry/package.xml) but are optional in
[CMake](src/mola_lidar_odometry/CMakeLists.txt). Their current
[binary dependency chain](https://github.com/MOLAorg/mola_academic_datasets/blob/3.1.1/mola_input_kitti_dataset/package.xml)
can install MRPT 3 and binary MOLA. The ROS message packages `mrpt_msgs`
and `mrpt_nav_interfaces` remain enabled.

### Vendored MOLA sources

The seven MOLA-related source trees are already vendored under `src/` in this
workspace: `mola`, `mola_common`, `mola_imu_preintegration`,
`mola_lidar_odometry`, `mola_sm_loop_closure`, `mola_state_estimation`
and `mp2p_icp`.

For the standard Husky installation, use these checked-in sources directly.
Do not clone over them, run `git pull` inside them, or recursively initialize
upstream submodules there. The upstream Git metadata was not retained; the
parent Husky commit pins the tracked source contents. A fresh clone of Husky
therefore supplies the same tracked snapshot, including the bundled robin-map,
ImGui and ImPlot sources.

The intended stack is MOLA 3.x. The [MuJoCo navigation configuration](../navigation_demo/src/README_MUJOCO.md)
was checked against `mola_lidar_odometry` 3.1.0. Several vendored components differ
from their declared-version upstream tags; those tags are comparison references,
not a replacement installation manifest. See the [MOLA source provenance](../../../../documentation/third_party_sources.md#mola-source-stack)
for exact references, comparison results and licensing notes.

KISS-Matcher and ROBIN are absent from the vendored `mola_sm_loop_closure`
snapshot. Its CMake configuration enables `MOLA_HAS_KISS_MATCHER` only if both
required source locations are present. The optional KISS-Matcher feature is
therefore disabled in this source configuration; do not fetch these dependencies
merely to reproduce the standard build.

The [MRPT math package](https://github.com/MRPT/mrpt_ros/blob/9acf68fb9944ccdce61358db32f9f45b618c872a/mrpt_libmath/package.xml)
and `mola_metric_maps` declare `nanoflann_vendor`. Let the dependencies resolve
it. Avoid forcing an extra header into the include path. Incremental point clouds
require nanoflann 1.10 or later and k-d tree baking requires 1.11 or later.

### Optional test datasets

Simulation and the four standalone odometry tests need no recordings.
For the optional KITTI, MulRan and RSLiDAR tests, first review the
[dataset terms](../../../../THIRD_PARTY_NOTICES.md#optional-test-data).
The recordings come from [mola_test_datasets 0.5.0](https://github.com/MOLAorg/mola_test_datasets/tree/3d1d930219b8b1187a8d19a4cd70b85258d34308).
The matching trajectories come from [mola_lidar_odometry 3.1.0](https://github.com/MOLAorg/mola_lidar_odometry/tree/87fc986a58684c3546d108c9232d35d963f27fb1/test).

From the repository root, run once before building MOLA. Skip the first two
Git commands if the pinned recording package is already present.

```bash
(
  set -eo pipefail
  cd ros2_ws/src/autonomy/mola/src
  git clone --no-checkout https://github.com/MOLAorg/mola_test_datasets.git mola_test_datasets
  git -C mola_test_datasets checkout --detach 3d1d930219b8b1187a8d19a4cd70b85258d34308

  tmp=$(mktemp -d)
  trap 'rm -rf -- "$tmp"' EXIT
  git init -q "$tmp"
  git -C "$tmp" fetch --depth=1 https://github.com/MOLAorg/mola_lidar_odometry.git 87fc986a58684c3546d108c9232d35d963f27fb1
  git -C "$tmp" archive FETCH_HEAD:test kitti_00_fragment_gt.tum \
    mulran_KAIST01_fragment_gt.tum rslidar_fragment_gt.tum | tar -xk -C mola_lidar_odometry/test
)
```

Git ignores these local inputs. Extraction preserves existing files. Reconfigure
after adding data. Local builds skip each test whose recording or trajectory
is missing. ROS build farm jobs require the complete set.

## Build or rebuild existing sources

From the repository root in a fresh Humble shell, rebuild without running APT, rosdep or a new clone.

```bash
bash documentation/installation_scripts/build_mola.sh
```

After a dependency change use `--install-deps` again. If a pinned package is
unavailable, inspect `apt-cache madison ros-humble-mrpt-libmaps` and your
[Humble repository configuration](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html).
Keep the release pin in place. If another stack is installed, check
`apt-cache rdepends --installed <package>` before considering any removals.
The script does not remove conflicting stacks. After switching from an old
build, move the MOLA workspace's `build`, `install` and `log` directories
aside and rebuild MOLA and dependent navigation packages.

## Verify and use

The script checks that the live and rosbag2 plugins resolve the local bridge and
MRPT 2.15 libraries from Humble. Inspect the results and record the full package
versions for reproducibility. Run these commands in a fresh terminal at the
repository root.

```bash
MOLA_WS="$PWD/ros2_ws/src/autonomy/mola"
source /opt/ros/humble/setup.bash
source "$MOLA_WS/install/local_setup.bash"
git rev-parse HEAD
git -C "$MOLA_WS/mrpt_ros_bridge" rev-parse HEAD
dpkg-query -W 'ros-humble-mrpt-lib*' ros-humble-gtsam ros-humble-nanoflann-vendor
ros2 pkg prefix mola_lidar_odometry
ros2 pkg xml mrpt_libros_bridge | grep '<version>'
ldd "$MOLA_WS/install/mola_bridge_ros2/lib/libmola_bridge_ros2.so" | grep -E 'mrpt|not found'
```

Expect a local odometry prefix, bridge 3.5.3, and no unresolved libraries.
Check that ROS simulation time advances and IMU timestamps follow the same
clock as LiDAR during the [mapping smoke test](../navigation_demo/src/README_MUJOCO.md).

Next open a **fresh Humble-only terminal** and follow the [navigation build guide](../navigation_demo/navigation_demo_build.md). Example, after installing the MuJoCo prerequisites:

```bash
bash documentation/installation_scripts/04_build_husky_workspace.sh --backend mujoco --with-navigation
```

For navigation runtime in each fresh terminal (not while building the platform or MOLA):

```bash
source documentation/scripts/source_repos.sh --backend mujoco --with-navigation
```

Select the same backend for build and runtime. The helper loads Humble, the MuJoCo overlay when enabled, the chosen platform, MOLA and the matching navigation install in order. To check mapping initialization, use the [MuJoCo mapping/navigation smoke test](../navigation_demo/src/README_MUJOCO.md) to verify it.
