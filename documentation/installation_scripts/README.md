# Install Husky simulation on ROS 2 Humble

Use Ubuntu 22.04 (Jammy). Run the commands from the root of
`husky-mobile-manipulation` as a normal user in a fresh Bash terminal without
Conda or other ROS overlays. The scripts locate the checkout from their own
paths and request `sudo` for system changes. Stop if a step fails.

## Backend selection

Choose one build. Use the same `--backend` value for scripts 03 and 04 and
the [environment helper](../scripts/source_repos.sh).

| Backend | Installation order | Platform targets | Gazebo and MuJoCo build flags |
| --- | --- | --- | --- |
| `gazebo` | 01 → 02 → 03 → 04 | `hsky_gazebo` | `1, 0` |
| `mujoco` | 01 → 03 → 05 → 04 | `hsky_mujoco` | `0, 1` |
| `all` | 01 → 02 → 03 → 05 → 04 | `hsky_gazebo`, `hsky_mujoco` | `1, 1` |

`all` builds both simulators into one installation. Launch one simulator at
a time. The pick-and-place task and navigation launch each select a single
simulator at runtime.

### First installation

[Script 01](01_install_ros2_humble_desktop.sh) installs Humble Desktop, ROS
development tools and Cyclone DDS, then initializes rosdep. It refreshes
APT indexes and installs required packages without a system-wide upgrade.
Skip it if you already have these prerequisites.

```bash
bash documentation/installation_scripts/01_install_ros2_humble_desktop.sh
```

[Script 02](02_install_gazebo_fortress.sh) installs Fortress, its simulated
controller plugin and the ROS bridges for clock, sensor and RGB-D data.
[Script 03](03_install_husky_dependencies.sh) installs common
build tools and updates rosdep. [Script 05](05_install_mujoco4.sh) builds the
MuJoCo overlay. [Script 04](04_build_husky_workspace.sh) resolves dependencies
and builds the selected packages.

For Gazebo Fortress alone, run the following.

```bash
bash documentation/installation_scripts/02_install_gazebo_fortress.sh
bash documentation/installation_scripts/03_install_husky_dependencies.sh --backend gazebo
bash documentation/installation_scripts/04_build_husky_workspace.sh --backend gazebo
```

For MuJoCo alone, use this sequence.

```bash
bash documentation/installation_scripts/03_install_husky_dependencies.sh --backend mujoco
bash documentation/installation_scripts/05_install_mujoco4.sh
bash documentation/installation_scripts/04_build_husky_workspace.sh --backend mujoco
```

For both simulators, use the combined build.

```bash
bash documentation/installation_scripts/02_install_gazebo_fortress.sh
bash documentation/installation_scripts/03_install_husky_dependencies.sh --backend all
bash documentation/installation_scripts/05_install_mujoco4.sh
bash documentation/installation_scripts/04_build_husky_workspace.sh --backend all
```

### MuJoCo 4 dependencies

Script 05 imports the revisions in [mujoco4.repos](mujoco4.repos), patches
the vendor version to 4.0.1 and builds `mujoco4_ws` alongside `ros2_ws`.
It verifies the source revisions and expected patch before building. APT
packages follow the configured repositories and are not pinned by that file.

The installer checks these Humble dependencies and probes CMake before building.

- ROS 2 control core components version 2.52.0 or later for namespaced CMake
  targets. See [ros2_control #2480](https://github.com/ros-controls/ros2_control/pull/2480).
- `ament_index_cpp` version 1.4.1 or later for the generated `version.h`
  header. See [ament_index #106](https://github.com/ament/ament_index/pull/106).

Review the proposed APT changes if a component needs upgrading. Rebuild
affected workspaces after changing shared ROS libraries. Script 04 and
the environment helper check that the vendor, bridge, messages, plugins
and 3D lidar packages resolve to the local overlay. See the
[MuJoCo installation guide](../../ros2_ws/src/mybotshop/hsky_mujoco/INSTALL.md)
for compatibility checks and troubleshooting.

## Add navigation or pick and place

Add either flag to script 04 on the first build or rerun it in a fresh
Humble-only terminal.

- `--with-pick-place` includes the MoveIt configuration and
  [pick-and-place package](../../ros2_ws/src/mybotshop/hsky_pick_place/README.md).
  The task requires an articulated manipulator. Use the tabletop launch
  instructions for the chosen simulator.
- `--with-navigation` requires the separate
  [MOLA overlay](../../ros2_ws/src/autonomy/mola/mola_build.md) first.
  Use `bash documentation/installation_scripts/build_mola.sh --install-deps`
  from the checkout root in a clean shell. This builds the pinned MRPT 2
  bridge alongside MOLA. Start a fresh terminal for script 04.
  Script 04 builds Simple A*, the state lattice planner, OctoMap server and
  `navigation_demo` in the
  [navigation workspace](../../ros2_ws/src/autonomy/navigation_demo/navigation_demo_build.md).
  Leave `COLCON_IGNORE` in place.

After building MOLA, the combined example below adds both options and runs
the selected tests. Substitute `gazebo` or `mujoco` for a single simulator.

```bash
bash documentation/installation_scripts/04_build_husky_workspace.sh \
  --backend all --with-navigation --with-pick-place --test
```

Script 04 sets `HSKY_ENABLE_GAZEBO` and `HSKY_ENABLE_MUJOCO` as shown in the
table before package discovery, rosdep, build and test. Outputs go to
`ros2_ws/{build,install,log}/<backend>`. Navigation uses the same layout
inside `ros2_ws/src/autonomy/navigation_demo`. A later build without an
optional package may leave its previous install in that backend directory.

## Source and launch

Start each runtime terminal at the repository root. Source only the build
you installed. Open a fresh terminal when switching backends or after a
sourcing failure.

For a single-host demo, run `source documentation/bashrc_examples/bashrc_example_ros` before `source_repos.sh` in **every** runtime terminal. The [optional profile](../scripts/README.md#local-simulation-dds-profile) defaults to localhost and domain 42. Running `source_repos.sh` alone keeps your current ROS settings.

For [Gazebo Fortress](../../ros2_ws/src/mybotshop/hsky_gazebo/README.md), run

```bash
source documentation/scripts/source_repos.sh --backend gazebo
ros2 launch hsky_gazebo fortress_united.launch.py
```

The default Gazebo Café world needs access to Gazebo Fuel until the models are cached. For a first run with local models, append `world:=narrow_corridor` to the launch command.

For [MuJoCo](../../ros2_ws/src/mybotshop/hsky_mujoco/README.md), run

```bash
source documentation/scripts/source_repos.sh --backend mujoco
ros2 launch hsky_mujoco mujoco_united.launch.py
```

MuJoCo uses GPU LiDAR by default. Without hardware EGL, append `lidar_backend:=cpu` to the launch command, including for headless runs.

If you built `all`, change only the source command to use `--backend all`.
For navigation, also add `--with-navigation` to the source command in each
terminal. For example, after the combined build above, check the installed
packages and shared pick-scene interface.

```bash
source documentation/scripts/source_repos.sh --backend all --with-navigation
ros2 pkg prefix hsky_gazebo
ros2 pkg prefix hsky_mujoco
ros2 pkg prefix navigation_demo
ros2 pkg prefix hsky_pick_place
ros2 interface show hsky_sim_interfaces/srv/ObservePickScene
```

The helper loads Humble, the MuJoCo overlay when selected, the platform,
then MOLA and the matching navigation overlay. It checks package prefixes
and manifests after sourcing. For manual navigation builds, `--with-mola`
loads MOLA without requiring the navigation install. Follow the
[navigation guide](../../ros2_ws/src/autonomy/navigation_demo/README.md)
or the [MuJoCo navigation example](../../ros2_ws/src/autonomy/navigation_demo/src/README_MUJOCO.md)
for runtime settings.

## Verify the build

With an initialized rosdep cache, `--plan` lists the package selection and
simulates dependency installation without compiling. For example, preview
the MuJoCo pick-and-place build after script 05.

```bash
bash documentation/installation_scripts/04_build_husky_workspace.sh \
  --backend mujoco --with-pick-place --plan
```

A navigation preview also requires the matching platform install and MOLA.
For `all`, both simulator packages must resolve in `ros2_ws/install/all`.

Run `--test` separately from `--plan`. Script 04 writes a fresh
`log/<backend>/test-results.*` directory in each workspace. To inspect one
run, pass its printed path to `colcon test-result --test-result-base <path> --verbose`.
A test failure keeps its exit status even if reporting fails.

The following offline tests use mock ROS and installation commands. They
exercise script selection and overlay checks. Validate compilation,
dependency resolution and simulator launches separately on a Humble system.

```bash
python3 -m pytest -q documentation/installation_scripts/test_backend_build.py \
  documentation/installation_scripts/test_build_mola.py \
  documentation/scripts/test_source_repos.py
```
