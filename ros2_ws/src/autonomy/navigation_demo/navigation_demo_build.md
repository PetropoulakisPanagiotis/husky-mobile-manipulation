# Navigation Demo — separate workspace

ROS 2 Humble, Simple A* or State Lattice, MOLA, OctoMap and either tracking controller. The platform build deliberately ignores `src/autonomy/`; leave `COLCON_IGNORE` unchanged. The MRPT interface packages (`mrpt_msgs`, `mrpt_nav_interfaces`) are required by both planners and GlobalPlanManager.

## Build

First install the chosen platform prerequisites ([installation guide](../../../../documentation/installation_scripts/README.md)) and build the [MOLA overlay](../mola/mola_build.md) from a Humble-only shell. Return to a fresh Humble-only terminal before running script 04. The backend build script can then build the platform and navigation closure while keeping their install directories separate:

```bash
# From the repository root; example for MuJoCo
bash documentation/installation_scripts/04_build_husky_workspace.sh --backend mujoco --with-navigation
```

Or build manually inside the existing navigation workspace, after sourcing the matching platform and MOLA overlays. Ensure dependencies are installed (the explicit script resolves the selected rosdep closure):

```bash
# From the repository root in a fresh terminal
source documentation/scripts/source_repos.sh --backend mujoco --with-mola
cd ros2_ws/src/autonomy/navigation_demo
colcon --log-base log/mujoco build --base-paths src ../simple_astar_planner/src ../husky_state_lattice_planner ../octomap_mapping-ros2 \
  --packages-up-to navigation_demo simple_astar_planner husky_state_lattice_planner octomap_server \
  --build-base build/mujoco --install-base install/mujoco --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/mujoco/local_setup.bash
```

For Gazebo, replace `mujoco` with `gazebo` in the helper command and all build, log and install paths.

## Launch

Source the selected platform and navigation stack in every fresh runtime terminal (from the repository root):

```bash
source documentation/scripts/source_repos.sh --backend mujoco --with-navigation
```

Replace `mujoco` with the build mode you installed. `--with-mola` loads MOLA before you build navigation. Use `--with-navigation` once the build succeeds. The helper is also available as `husky_source` in the [Bash example](../../../../documentation/bashrc_examples/bashrc_example_ros).

Check `ros2 pkg prefix navigation_demo`, `simple_astar_planner`, `husky_state_lattice_planner`, `mola_lidar_odometry` and `octomap_server` (one package per command). Verify `ros2 interface show navigation_demo/msg/ControllerCompletion`.

## Select a runtime profile

Follow the [navigation guide](README.md) for a planning-only Gazebo example,
planner and controller selection, and command routing. For MuJoCo, use
`mode:=sim sim_backend:=mujoco` and the [MuJoCo smoke test](src/README_MUJOCO.md).

If you changed the simulator namespace or footprint, set `bringup.namespace`
and `bringup.configs.robot_envelope` to match in a copy of the
[bringup profile](src/config/navigation_bringup.yaml). Pass the absolute path
to that copy with `config_file`. Keep execution disabled while you check the
simulation clock, TF, odometry, grids and obstacle cloud.
