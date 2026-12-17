# Build MuJoCo 4 on ROS 2 Humble

Build the pinned vendor and bridge against MuJoCo 4.0.1 in `mujoco4_ws` alongside `ros2_ws`. The Humble bridge binary uses MuJoCo 3.x. [Upstream MuJoCo 4 compatibility](https://github.com/ros-controls/mujoco_ros2_control/issues/351)

These steps assume the [Husky dependencies](../../../../documentation/installation_scripts/README.md) are installed. For pick and place on a minimal Humble setup, include `ros-humble-moveit`, `python3-scipy` and `ros-humble-ros2topic`. The recovery check uses `ros2 topic` to read the final action status.

## Recommended installation

From the Husky repository root, in a fresh terminal without Conda or another ROS overlay sourced:

```bash
bash documentation/installation_scripts/05_install_mujoco4.sh
```

Script 05 imports the revisions in [mujoco4.repos](../../../../documentation/installation_scripts/mujoco4.repos), applies the MuJoCo 4.0.1 vendor patch, verifies ROS dependencies and builds the separate overlay. It accepts the expected already-patched vendor checkout on reruns, but refuses unexpected revisions, edits or stale incompatible MuJoCo artifacts. It does not build `ros2_ws` or reset existing checkouts.

### Minimum dependency versions

| Dependency | Minimum for the identified build failure | Reason |
| --- | --- | --- |
| `hardware_interface`, `controller_interface`, `controller_manager`, `controller_manager_msgs`, `transmission_interface` | 2.52.0 (Humble ros2_control) | Required namespaced CMake target exports; [ros2_control #2480](https://github.com/ros-controls/ros2_control/pull/2480). |
| `ament_index_cpp` | 1.4.1 | Generated `ament_index_cpp/version.h`; [ament_index #106](https://github.com/ament/ament_index/pull/106). |
| Humble `launch` | 1.0.13 | Shared Husky launch helpers import `LaunchLogDir`; explicit scripts 03/04 check this import. |

The installer checks the individual ROS 2 control components, not just the `ros2_control` metapackage. It requests targeted upgrades when needed, without a full system upgrade. It also checks the actual CMake exports and version header before building. The bridge compiled successfully with ros2_control 2.54.4 and ament_index_cpp 1.4.1 on Ubuntu 22.04; runtime compatibility requires separate validation.

These are shared system packages. Review APT's plan before upgrading and rebuild dependent workspaces, including controller and hardware plugins, when necessary. Do not run `apt autoremove` as part of this installation.

### Clean shell

If `.bashrc` automatically sources an existing ROS workspace, opening a new terminal may not be sufficient. For installation or compilation, use a clean shell:

```bash
env -i HOME="$HOME" USER="$USER" TERM="$TERM" \
  PATH=/usr/local/bin:/usr/bin:/bin bash --noprofile --norc
```

Return to the repository root and run the installer. This minimal shell is intended for building, not GUI demos; for GUI runtime use a fresh terminal with the required display/session environment but no unrelated ROS overlays.

## Manual installation (alternative)

Use these steps instead of script 05. They assume the two source destinations do not yet exist. Preserve existing source checkouts and local modifications; do not reclone over them.

From the Husky repository root:

```bash
HUSKY_ROOT="$PWD"
source /opt/ros/humble/setup.bash
```

If the installed component versions are below the requirements above, review and perform targeted updates before compiling. No full ROS or Ubuntu upgrade is required for the two observed errors:

```bash
sudo apt update
apt-get -s install --no-remove \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-hardware-interface ros-humble-controller-interface \
  ros-humble-controller-manager ros-humble-controller-manager-msgs \
  ros-humble-transmission-interface ros-humble-ament-index-cpp
```

If the proposed changes are acceptable, install the same packages:

```bash
sudo apt-get install --no-remove \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-hardware-interface ros-humble-controller-interface \
  ros-humble-controller-manager ros-humble-controller-manager-msgs \
  ros-humble-transmission-interface ros-humble-ament-index-cpp
```

Build the overlay using the original pinned source revisions:

```bash
sudo apt install libassimp-dev libglvnd-dev libglfw3-dev python3-pyqt5 xdotool ros-humble-gripper-controllers ros-humble-tinyxml2-vendor ros-humble-ros2-control-cmake

mkdir -p "$HUSKY_ROOT/mujoco4_ws/src"
git clone https://github.com/pal-robotics/mujoco_vendor.git \
  "$HUSKY_ROOT/mujoco4_ws/src/mujoco_vendor"
git -C "$HUSKY_ROOT/mujoco4_ws/src/mujoco_vendor" checkout --detach \
  3820191e91d9447e633ed0316f0331f43edae4d5
sed -i 's/^set(MUJOCO_VERSION "4\.0\.0")$/set(MUJOCO_VERSION "4.0.1")/' \
  "$HUSKY_ROOT/mujoco4_ws/src/mujoco_vendor/CMakeLists.txt"
grep -Fx 'set(MUJOCO_VERSION "4.0.1")' \
  "$HUSKY_ROOT/mujoco4_ws/src/mujoco_vendor/CMakeLists.txt"

git clone https://github.com/ros-controls/mujoco_ros2_control.git \
  "$HUSKY_ROOT/mujoco4_ws/src/mujoco_ros2_control"
git -C "$HUSKY_ROOT/mujoco4_ws/src/mujoco_ros2_control" checkout --detach \
  5a53723b4007e7b78f4693f803ecd54a9c0b8203

cd "$HUSKY_ROOT/mujoco4_ws"
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --packages-up-to mujoco_vendor mujoco_ros2_control mujoco_ros2_control_msgs \
  mujoco_ros2_control_plugins mujoco_3d_lidar \
  --cmake-clean-cache \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

## Build the Husky packages

On a new machine follow the [installation guide](../../../../documentation/installation_scripts/README.md). Run script 01, script 03 with `--backend mujoco`, then script 05. For both simulators, also run script 02 after script 01 and select `--backend all` for scripts 03 and 04. Run the following commands from the repository root in a fresh terminal.

```bash
bash documentation/installation_scripts/04_build_husky_workspace.sh --backend mujoco
# Optional MoveIt and pick-and-place support:
bash documentation/installation_scripts/04_build_husky_workspace.sh --backend mujoco --with-pick-place
# Preview the dependency closure or add --test to build and test:
bash documentation/installation_scripts/04_build_husky_workspace.sh --backend mujoco --plan
```

Script 04 sources the pinned overlay, selects dependencies with colcon, runs rosdep only on that closure, and builds into `ros2_ws/{build,install,log}/mujoco`. `--backend all` uses `all` instead and requires both simulator prerequisites. For manual builds the corresponding flags are `HSKY_ENABLE_MUJOCO=1 HSKY_ENABLE_GAZEBO=0` (or both `1` for `all`); flags must also be set before rosdep and package discovery. They do not globally exclude packages from unrestricted builds.

If your old workspace generated `hsky_mujoco/srv/ObservePickScene`, follow the [interface migration](../hsky_pick_place/README.md#upgrade-an-existing-workspace). Separate build directories do not guarantee compatibility with upgraded system ROS libraries.

## Source and launch

From the repository root in each fresh runtime terminal:

```bash
source documentation/scripts/source_repos.sh --backend mujoco
ros2 launch hsky_mujoco mujoco_united.launch.py
```

Use `--backend all` for a combined build. Source one platform per terminal. For [navigation](../../autonomy/navigation_demo/navigation_demo_build.md), install MOLA first and add `--with-navigation` to both script 04 and `source_repos.sh`. See [README.md](README.md) for driving, spawn pose, inertial profiles, frozen arm, LiDAR and manipulation.

## Troubleshooting build dependencies

If CMake reports missing `hardware_interface::hardware_interface`, `controller_manager::controller_manager` or `transmission_interface::transmission_interface`, check the installed versions of those individual packages, not only the metapackage. If compilation fails with `ament_index_cpp/version.h: No such file or directory`, check the ament index version.

```bash
dpkg-query -W ros-humble-hardware-interface ros-humble-controller-interface \
  ros-humble-controller-manager ros-humble-controller-manager-msgs \
  ros-humble-transmission-interface ros-humble-ament-index-cpp
apt-cache policy ros-humble-hardware-interface ros-humble-ament-index-cpp
dpkg -L ros-humble-ament-index-cpp | grep '/version.h$'
```

After resolving the dependencies, rerun script 05 in a clean shell or repeat the overlay build with `--cmake-clean-cache`. No new clone is required. A setuptools `setup.py install` deprecation warning by itself is not a build failure. The `MUJOCO_PLUGIN_DIR not set` warning concerns plugin discovery by the standalone `simulate` binary; verify the ROS bridge loads the required plugins during runtime before copying libraries manually.

## Local simulation on WSL

If ROS services time out, Cyclone DDS runs out of participant indices or
scan topics appear without data, try the [WSL Cyclone DDS profile](../../../../documentation/network_resources/dds_files/README.md).
Use `cyclonedds_wsl.xml` in each terminal inside the same WSL instance. It
sets a 1400-byte message limit, 1280-byte fragments and automatic participant
indices through 60. Keep `ROS_LOCALHOST_ONLY=1` and use the same domain in all terminals.

The GPU lidar logs the GL renderer for each scanner. On WSL it can be a
hardware-backed D3D12 device. If the renderer is `llvmpipe` or `softpipe`,
use `lidar_backend:=cpu` or disable scanning with `use_lidar:=false`.
