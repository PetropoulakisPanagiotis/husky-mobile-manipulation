# Simulation helper scripts

| Utility | Purpose |
| --- | --- |
| [source_repos.sh](source_repos.sh) | Load the selected simulation build and optional navigation overlays into the current Bash session. |
| [update_package_map.py](update_package_map.py) | Refresh the [offline package map](../system_architecture.html#dependencies) from ROS manifests. Use `--check` to validate it without writing. |
| [ros2_clean.sh](ros2_clean.sh) | Preview or stop a dedicated simulation process group. See [process cleanup](../ros2_common_commands.md#stop-a-simulation). |
| [make_python_executable.sh](make_python_executable.sh) | Preview and change execute permissions for selected Python files. |

## Workspace environment

Follow the [installation guide](../installation_scripts/README.md) first.
Use the same `--backend` value for scripts 03 and 04 and for runtime setup.
From the root of `husky-mobile-manipulation`, source the matching build in
each fresh terminal.

```bash
source documentation/scripts/source_repos.sh --backend gazebo
```

Choose `gazebo` for Fortress, `mujoco` for MuJoCo 4, or `all` for the
combined build. The helper loads Humble, the MuJoCo overlay for `mujoco`
or `all`, then `ros2_ws/install/<backend>`.

For [navigation](../../ros2_ws/src/autonomy/navigation_demo/navigation_demo_build.md),
add `--with-navigation` to script 04 and to the source command. For example,
after building the MuJoCo navigation stack, run

```bash
source documentation/scripts/source_repos.sh --backend mujoco --with-navigation
ros2 pkg prefix hsky_mujoco
ros2 pkg prefix mola_lidar_odometry
ros2 pkg prefix navigation_demo
```

This loads [MOLA](../../ros2_ws/src/autonomy/mola/mola_build.md) followed by
the matching navigation install, including both planners and OctoMap server.
For a manual navigation build, use `--with-mola` instead to load only MOLA
on top of the platform. For manipulation, pass `--with-pick-place` to
script 04. Pick and place installs into the platform overlay and needs no
extra source flag.

The helper checks the requested setup files, rejects conflicting ROS, CMake
and colcon prefixes, and verifies the final package locations and manifests.
Open a fresh terminal after a sourcing error, when switching backends, or
when dropping a previously sourced overlay.

If your `.bashrc` automatically loads an unrelated workspace, start a clean
build shell from the repository root. This retains the current directory and
omits graphical session variables. Use a normal desktop terminal for GUI demos.

```bash
env -i HOME="$HOME" USER="$USER" TERM="${TERM:-xterm}" \
  PATH=/usr/local/bin:/usr/bin:/bin bash --noprofile --norc
source /opt/ros/humble/setup.bash
```

## Local simulation DDS profile

In a fresh runtime terminal, source the [Bash example](../bashrc_examples/bashrc_example_ros)
from the repository root. It loads Humble when installed and defines
`husky_source` without loading a simulator. Select your build separately.

```bash
source documentation/bashrc_examples/bashrc_example_ros
husky_source --backend gazebo
```

The example finds the checkout from its own location. Set `HUSKY_ROOT` to
the checkout directory before sourcing a copy stored elsewhere. The
`husky_source` shortcut works from any directory. Optional
[history settings](../bashrc_examples/bashrc_example_increased_history) are separate.

The example uses these defaults for single-host simulation. Set overrides
before sourcing it. Calling `source_repos.sh` directly leaves these variables
unchanged.

| Variable | Default | Purpose |
| --- | --- | --- |
| `ROS_LOCALHOST_ONLY` | `1` | Keep ROS discovery and traffic on the local host. |
| `ROS_DOMAIN_ID` | `42` | Use a shared domain for terminals working with one simulator. |
| `RMW_IMPLEMENTATION` | `rmw_cyclonedds_cpp` | Select the middleware installed by script 01. |

For explicit loopback discovery, use the [optional Cyclone DDS XML examples](../network_resources/dds_files/README.md).
They include a WSL profile for smaller packets. The shell template leaves
`CYCLONEDDS_URI` unchanged.

Use an unused domain for each independent simulation. Both simulator
launches publish a global `/clock`. Match the settings across cooperating
terminals and restart running nodes after changing them. For discovery
issues or WSL settings, see the
[local MuJoCo notes](../../ros2_ws/src/mybotshop/hsky_mujoco/INSTALL.md#local-simulation-on-wsl).

## Development checks

From the repository root, run the environment tests and check the package map.

```bash
python3 documentation/scripts/test_source_repos.py
python3 documentation/scripts/update_package_map.py --check
```

The permission helper is optional. For a new Python entry point, run
`bash documentation/scripts/make_python_executable.sh` and choose a narrow
source directory. A comma-separated filter selects immediate parent folder
names. The tool skips `__init__.py`, already executable files, Git metadata,
Python caches and colcon output directories. Review the list before confirming
`chmod a+x`.
