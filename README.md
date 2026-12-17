# **Husky ROS 2 — Unified Simulation & Mobile Manipulation Framework**

Drive a Husky A200, plan a route and use its xArm6 to move objects in **Gazebo Fortress** or **[MuJoCo 4](ros2_ws/src/mybotshop/hsky_mujoco/README.md)**. Both simulators share the ROS 2 Humble robot description, navigation stack and MoveIt 2 task interface.

[Quick start](#quick-start) · [Watch the demo](docs/demo.mp4) · [Simulation guides](documentation/README.md) · [Contributing](CONTRIBUTING.md) · [Security](SECURITY.md)

[![Watch the Husky demo with navigation, arm planning and pick-and-place](images/simulator.png)](docs/demo.mp4)

The video includes a brief look at the lab robot. This release supports simulation only.

## Simulation capabilities

✅ **[Explore 12 paired worlds](ros2_ws/src/mybotshop/hsky_worlds/README.md)** — Use the same layout name in Gazebo and MuJoCo to compare simulated motion and sensor data.

✅ **[Plan and follow paths](#navigation)** — Set a goal in RViz, plan with A* or a state lattice, and track the path with Adaptive Pure Pursuit or the nonlinear pose controller.

✅ **[Plan arm motions with MoveIt 2](#manual-moveit-planning)** — Drag the xArm6 end effector to a target in RViz, preview the planned trajectory and execute it.

✅ **[Build pick-and-place tasks in Python](ros2_ws/src/mybotshop/hsky_pick_place/README.md)** — Reuse the [MoveIt and gripper helpers](ros2_ws/src/mybotshop/hsky_pick_place/hsky_pick_place/robot.py) to script tabletop picks and basket placements.

✅ **[Filter the moving arm from Ouster scans](ros2_ws/src/mybotshop/hsky_lidar_filtering/hsky_self_filtering_core/README.md)** — The self-filter loads robot geometry once and updates link poses from TF for each scan to remove returns from the robot itself.

## Quick start

Use **Ubuntu 22.04** and a fresh Bash shell for each build or runtime session. This workspace targets simulation only. Run the commands from the repository root.

```bash
git clone https://github.com/PetropoulakisPanagiotis/husky-mobile-manipulation.git
cd husky-mobile-manipulation
```

### 1. Install dependencies

Run script 01 if you need ROS 2 Humble Desktop, development tools and rosdep. These scripts install system packages using sudo.

```bash
bash documentation/installation_scripts/01_install_ros2_humble_desktop.sh
```

### 2. Build the workspace

For Gazebo Fortress with the arm demos, run the following.

```bash
bash documentation/installation_scripts/02_install_gazebo_fortress.sh
bash documentation/installation_scripts/03_install_husky_dependencies.sh --backend gazebo
bash documentation/installation_scripts/04_build_husky_workspace.sh --backend gazebo --with-pick-place
```

For **[MuJoCo 4](ros2_ws/src/mybotshop/hsky_mujoco/INSTALL.md)**, use this sequence after script 01.

```bash
bash documentation/installation_scripts/03_install_husky_dependencies.sh --backend mujoco
bash documentation/installation_scripts/05_install_mujoco4.sh
bash documentation/installation_scripts/04_build_husky_workspace.sh --backend mujoco --with-pick-place
```

For both simulators in one installation, follow the [combined build](documentation/installation_scripts/README.md#first-installation) with `--backend all`. Add `--with-pick-place` to script 04 for the MoveIt demos. [Navigation](#navigation) needs its own MOLA overlay.

### 3. Source the workspace

In each new terminal, select the build you installed. Use `--backend all` for the combined build. Run one simulator at a time.

For a single-host demo, run `source documentation/bashrc_examples/bashrc_example_ros` before `source_repos.sh` in **every** runtime terminal. The [optional profile](documentation/scripts/README.md#local-simulation-dds-profile) defaults to localhost and domain 42. Running `source_repos.sh` alone keeps your current ROS settings.

```bash
source documentation/scripts/source_repos.sh --backend gazebo
ros2 launch hsky_gazebo fortress_united.launch.py
```

The default Gazebo Café world needs access to Gazebo Fuel until the models are cached. For a first run with local models, append `world:=narrow_corridor` to the launch command.

Or launch the [MuJoCo Café demo](ros2_ws/src/mybotshop/hsky_mujoco/README.md).

```bash
source documentation/scripts/source_repos.sh --backend mujoco
ros2 launch hsky_mujoco mujoco_united.launch.py world:=cafe
```

MuJoCo uses GPU LiDAR by default. Without hardware EGL, append `lidar_backend:=cpu` to the launch command, including for headless runs.

## Simulation demos

Stop the previous simulator before starting a new demo. The examples below use the Gazebo build.

### Navigation

Build [MOLA](ros2_ws/src/autonomy/mola/mola_build.md) first. Then run script 04 in a fresh terminal to build both planners, OctoMap and the [navigation workspace](ros2_ws/src/autonomy/navigation_demo/navigation_demo_build.md).

```bash
bash documentation/installation_scripts/04_build_husky_workspace.sh \
  --backend gazebo --with-navigation --with-pick-place
```

Start the simulator in one terminal and the navigation stack in another.

```bash
# Terminal 1
source documentation/scripts/source_repos.sh --backend gazebo --with-navigation
ros2 launch hsky_gazebo fortress_united.launch.py use_rviz:=false
```

```bash
# Terminal 2
source documentation/scripts/source_repos.sh --backend gazebo --with-navigation
ros2 launch navigation_demo navigation_bringup.launch.py \
  mode:=sim sim_backend:=gazebo planner_backend:=simple_astar \
  start_controller:=false navigation_rviz:=true
```

Wait for the occupancy grid to update, then set a **2D Goal Pose** in free space. This example plans a path with tracking disabled. See [controller selection and activation](ros2_ws/src/autonomy/navigation_demo/README.md#select-a-planner-and-controller) to follow the path, or use the [MuJoCo navigation procedure](ros2_ws/src/autonomy/navigation_demo/src/README_MUJOCO.md).

### Manual MoveIt planning

```bash
# Terminal 1: simulation without platform RViz
source documentation/scripts/source_repos.sh --backend gazebo
ros2 launch hsky_gazebo fortress_united.launch.py \
  use_manipulator_control:=true inertial_profile:=physical \
  top_accessory:=basket use_wrist_camera:=true use_rviz:=false

# Terminal 2: MoveIt planning server and dedicated RViz
source documentation/scripts/source_repos.sh --backend gazebo
ros2 launch hsky_moveit_config move_group.launch.py \
  use_sim_time:=true top_accessory:=basket use_wrist_camera:=true use_rviz:=true
```

The default platform RViz shows the robot and sensors without loading MoveIt. For arm planning, the dedicated MoveIt RViz receives the semantic model and kinematics parameters from the MoveIt launch. Select the `arm` group, drag the end-effector marker and use **Plan** / **Execute**. Match the accessory and wrist-camera arguments in both launches. Gazebo environment objects are not automatically imported into MoveIt.

### Pick-and-place

```bash
# Terminal 1: tabletop simulation, MoveIt and grasp bridge
source documentation/scripts/source_repos.sh --backend gazebo
ros2 launch hsky_pick_place pick_place_sim.launch.py top_accessory:=basket use_rviz:=true

# Terminal 2: move the cube across the table
source documentation/scripts/source_repos.sh --backend gazebo
ros2 run hsky_pick_place pick_place \
  --pick 0.48 -0.12 0.10 --place 0.48 0.12 0.10
```

For a basket placement, restart the tabletop demo with the open basket and run this command in the second terminal.

```bash
ros2 run hsky_pick_place pick_place \
  --pick 0.48 -0.12 0.10 --place-in-basket
```

Coordinates are in metres in `arm_link_base`. Keep the base stationary. The demo uses Gazebo ground truth for the predefined cube and table, not camera-based object detection.

See the [pick-and-place README](ros2_ws/src/mybotshop/hsky_pick_place/README.md) for the full Café example, cameras and task recovery.

---

## Explore the workspace

- [Robot description](ros2_ws/src/mybotshop/hsky_description/README.md) and [sensor filtering](ros2_ws/src/mybotshop/hsky_lidar_filtering/hsky_self_filtering_core/README.md)
- [Gazebo profiles](ros2_ws/src/mybotshop/hsky_gazebo/README.md) and [MuJoCo scenes](ros2_ws/src/mybotshop/hsky_mujoco/README.md)
- [Architecture and package map](documentation/system_architecture.html) — open locally in a browser to follow launch files, nodes and dependencies.
- [Shell templates](documentation/bashrc_examples/), [network and device checks](documentation/network_resources/README.md), [Cyclone DDS examples](documentation/network_resources/dds_files/README.md) and [ROS 2 commands](documentation/ros2_common_commands.md)

## Contributors

- **Panagiotis Petropoulakis** — [GitHub](https://github.com/PetropoulakisPanagiotis)
- **Chen Jun** — [GitHub](https://github.com/tequila3unset)

---

## 🏛 Academic Affiliation

### Prof. Dr.-Ing. André Borrmann

**Chair of Computing in Civil and Building Engineering (CCBE)**  
TUM School of Engineering and Design  
[https://www.cee.ed.tum.de/ccbe/home/](https://www.cee.ed.tum.de/ccbe/home/)

**TUM Georg Nemetschek Institute (GNI)**  
*Artificial Intelligence for the Built World*  
Technical University of Munich (TUM)  
[https://www.mdsi.tum.de/gni/startseite/](https://www.mdsi.tum.de/gni/startseite/)

Research focus includes computational methods for the lifecycle of built facilities, digital twinning, robotic construction, AI-driven modeling, and AI-supported methods for the built environment.

### Prof. Dr.-Ing. habil. Alois Christian Knoll

**Chair of Robotics, AI and Real-time Systems**  
TUM School of Computation, Information and Technology  
[https://www.ce.cit.tum.de/air/home/](https://www.ce.cit.tum.de/air/home/)

Research areas include cognitive robotics, machine learning, human-robot interaction, and real-time AI systems.

---

## Acknowledgments and Third-Party Software

We gratefully acknowledge funding from the German Research Foundation (DFG) through FOR 5672 (project 517965147), subproject A “Generic framework for simulating and executing robotized construction”.

We thank [Chen Jun](https://github.com/tequila3unset) for developing the original MoveIt 2 [pick-and-place demo](ros2_ws/src/mybotshop/hsky_pick_place/README.md) for tabletop grasps and basket placement during his work as a student assistant at TUM.

We thank [MYBOTSHOP](https://mmp.mybotshop.de/projects/robot_mmp_husky/html/index.html) for supplying the Husky platform and Salman Omar Sohail for his support.

Our team at TUM developed the [robot description](ros2_ws/src/mybotshop/hsky_description/) and [Gazebo integration](ros2_ws/src/mybotshop/hsky_gazebo/). The simulation models incorporate assets from Clearpath Robotics, UFACTORY, Robotiq contributors and Intel RealSense. See the [model credits](ros2_ws/src/mybotshop/hsky_description/meshes/vendor/README.md) and [Café attribution](ros2_ws/src/mybotshop/hsky_mujoco/worlds/cafe_assets/ATTRIBUTION.md).

We also acknowledge the developers of [ROS 2](https://docs.ros.org/en/humble/), [Gazebo Fortress](https://gazebosim.org/docs/fortress/), [ros2_control](https://control.ros.org/humble/), [MoveIt 2](https://github.com/moveit/moveit2), [Nav2](https://docs.nav2.org/), [MOLA](https://github.com/MOLAorg/mola/) and [MRPT](https://docs.mrpt.org/).

## License

Original project contributions are licensed under the MIT
License unless otherwise specified.

Individual packages and third-party components retain their
respective licenses and copyright notices.

See [LICENSE](LICENSE) and
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) for details.

---

## Citation

If you use this repository or its components in your research,
please cite this software repository.

**Panagiotis Petropoulakis, Chen Jun, Martin Slepicka, Mohammad Reza Kolani,
André Borrmann, and Alois Christian Knoll.**

*Husky ROS 2: A Modular Framework for Autonomous Navigation,
Traversability, and Mobile Manipulation.*  
Technical University of Munich (TUM), 2026.

[Software repository](https://github.com/PetropoulakisPanagiotis/husky-mobile-manipulation)

### BibTeX

```bibtex
@misc{petropoulakis2026husky,
  author = {Petropoulakis, Panagiotis and
            Chen, Jun and
            Slepicka, Martin and
            Kolani, Mohammad Reza and
            Borrmann, André and
            Knoll, Alois Christian},
  title  = {{Husky ROS 2}: A Modular Framework for Autonomous
            Navigation, Traversability, and Mobile Manipulation},
  year   = {2026},
  howpublished = {GitHub repository},
  url    = {https://github.com/PetropoulakisPanagiotis/husky-mobile-manipulation}
}
```
