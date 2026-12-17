# Pick and place in simulation

[MuJoCo 4 · three-terminal quick start](../hsky_mujoco/README.md#tabletop-pick-and-place)

## Choose a backend

Use [build script 04](../../../../documentation/installation_scripts/README.md) with
`--with-pick-place`. Source the same build in each fresh terminal with
`source documentation/scripts/source_repos.sh --backend <build>`. The task CLI
selects a simulator and defaults to Gazebo. For MuJoCo, pass `--backend mujoco`
to every task command, including `--resume-place`. Both simulators require an
articulated manipulator and a world with a pick station.

| Build (`--backend`) | Simulator packages included | Task CLI option |
| --- | --- | --- |
| `gazebo` | Gazebo Fortress | `--backend gazebo` |
| `mujoco` | MuJoCo 4 with its [overlay](../hsky_mujoco/INSTALL.md) | `--backend mujoco` |
| `all` | Both | `--backend gazebo` or `--backend mujoco` |

### Follow one pick

The [command entry](setup.cfg) maps `ros2 run hsky_pick_place pick_place`
directly to `main()` in [cli.py](hsky_pick_place/cli.py). Follow the scene checks,
pickup, transport, release and recovery. [geometry.py](hsky_pick_place/geometry.py)
works in metres and radians. [robot.py](hsky_pick_place/robot.py) handles
ROS actions, cancellation and reconciling simulator state with MoveIt.

Both simulators use [hsky_sim_interfaces/srv/ObservePickScene](../hsky_sim_interfaces/srv/ObservePickScene.srv).
Gazebo publishes the service at `observe_pick_scene` and uses `link_cmd_srv` to
attach or detach the cube. MuJoCo serves `pick_scene/observe` and engages a grasp
at `pick_scene/grasp` after both pads touch. Opening the pads releases the cube.
Only MuJoCo measures `pad_contact`.

The task requires a working scene observer. It compares the simulator's grasp
state with the MoveIt attachment before motion and measures the cube after
release. If the service is missing, verify that both the simulator and the
task use the same sourced build and namespace.

### Upgrade an existing workspace

If your previous build generated the observation service in another package,
update external Python clients to use
`from hsky_sim_interfaces.srv import ObservePickScene`. Rebuild both the
simulator and task in fresh build and install directories with the
[backend options](#choose-a-backend) above. Source the new build and check the
installed type with `ros2 interface show hsky_sim_interfaces/srv/ObservePickScene`.

## Gazebo Fortress tabletop demo

This Gazebo Fortress demo puts a 4 cm cube on a table in front of the Husky.
Give the xArm6 the coordinates of the cube's **center** and its destination.
Both are in metres in `arm_link_base`, with positive Z up. Keep the base stationary.

With the repository's ROS 2 Humble and Fortress dependencies installed, build
from the repository root.

```bash
sudo apt install ros-humble-moveit ros-humble-ign-ros2-control ros-humble-ros2topic
bash documentation/installation_scripts/04_build_husky_workspace.sh --backend gazebo --with-pick-place
```

Launch from the repository root in a fresh terminal.

```bash
source documentation/scripts/source_repos.sh --backend gazebo
ros2 launch hsky_pick_place pick_place_sim.launch.py use_rviz:=true
```

Add `headless:=true use_rviz:=false` to run without windows. `use_rviz` defaults to `false` and enables only the dedicated MoveIt RViz when requested. For a GUI on WSLg,
use `render_engine:=ogre`. If WSL discovers ROS services but calls time out
with the default Fast DDS middleware, install `ros-humble-rmw-cyclonedds-cpp`.
In both terminals, run `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` before
starting the launch or the task. For localhost discovery or dropped camera data,
see the [WSL settings](../hsky_mujoco/INSTALL.md#local-simulation-on-wsl).

The demo uses Gazebo's clock and fixes the robot at
its tabletop starting pose. Its eight launch options are `namespace`, `headless`, `use_rviz`,
`top_accessory`, `front_storage_box_divider`, `use_wrist_camera`, `use_basket_camera`, and `render_engine`.
Run `ros2 launch hsky_pick_place pick_place_sim.launch.py --show-args` for their
defaults. Use the same robot namespace for both commands, for example
`namespace:=lab` at launch and `--namespace lab` at pickup. Once the controllers
are active, open a second terminal at the repository root and run the task.

```bash
source documentation/scripts/source_repos.sh --backend gazebo
ros2 run hsky_pick_place pick_place \
  --pick 0.48 -0.12 0.10 --place 0.48 0.12 0.10
```

To stream both RGB-D cameras with software rendering on headless WSL, use
this simulation launch in the first terminal.

```bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch hsky_pick_place pick_place_sim.launch.py \
  headless:=true top_accessory:=basket use_basket_camera:=true use_wrist_camera:=true
```

The default namespace publishes the two color streams on
`/husky/basket_camera/color/image` and `/husky/wrist_camera/color/image`.

The MoveIt launch starts one task owner per robot namespace. The CLI claims
the robot before reading the scene. A second command for the same robot exits
before sending any motion. The CLI releases its claim at exit. If the task owner
restarts, it reads the recorded session and checks for its live ROS publisher.
A client process that has disappeared gives up its claim after ROS discovery.

Before moving, the client compares the pickup point and requested size with
the simulated cube and updates the planning scene. It checks tabletop support
and checks the destination approach with the expected load and known obstacles.
For tabletop placement it also checks the loaded horizontal transfer before opening
the gripper. The arm approaches from above and closes the gripper. Gazebo
checks that the tool's grasp point lies inside the measured cube collision box,
then creates a joint to the wrist.
After lifting, the CLI uses the measured grasp offset to check the release and
approach poses. It carries the cube, lowers it, opens the gripper and retreats.
The CLI samples the cube in Gazebo until its center and orientation settle,
synchronizes the measured resting pose with MoveIt, and reports the center.
An interrupted or failed retreat still returns a failure and the client
attempts this measurement once it has confirmed that the cube was released.
Coordinates above the tabletop are not resting positions.

To pick the cube up again, use its new position as `--pick`. For example, swap
the two triples in the command above to move it back. On this table, the cube
center rests at Z = 0.10 m. Choose X and Y so the whole cube fits on the
surface and both the grasp and approach poses are within reach. Give the
cube's actual position for each new pick. To inspect its position in the
Gazebo **world** frame, run `ign model -m pick_cube -p`. At the documented
destination the world coordinates are approximately (0.661, 0.120, 0.497) m.

### Pick up the cube in the Café world

The [Gazebo Café models](../hsky_gazebo/README.md#united-simulation) need Fuel access until cached.
Start the following three processes in separate sourced terminals. The Café
world includes the table, cube and Gazebo grasp plugin. Keep the base at the
initial pose for the coordinates below.

```bash
# Terminal 1
ros2 launch hsky_gazebo fortress_united.launch.py \
  world:="$(ros2 pkg prefix --share hsky_gazebo)/worlds/cafe_pick_place.sdf" \
  use_manipulator_control:=true inertial_profile:=physical \
  top_accessory:=basket initialize_gripper:=false use_rviz:=false

# Terminal 2
ros2 launch hsky_moveit_config move_group.launch.py use_sim_time:=true top_accessory:=basket use_rviz:=true

# Terminal 3 — exposes link_cmd_srv and observe_pick_scene to the task
ros2 run hsky_gazebo attacher --ros-args -r __ns:=/husky -p use_sim_time:=true
```

In a fourth terminal, pick the cube from the table and place it in the open basket.

```bash
ros2 run hsky_pick_place pick_place --pick 0.48 -0.12 0.10 --place-in-basket
```

### From the table into the robot's basket

Start a fresh simulation with the open basket mounted.

```bash
ros2 launch hsky_pick_place pick_place_sim.launch.py top_accessory:=basket use_rviz:=true
```

For one compartment, add `front_storage_box_divider:=false` to the platform launch. Both divider settings accept `--place-in-basket` when `top_accessory:=basket`.

In the second terminal, give the pickup point and select the basket as the
destination.

```bash
ros2 run hsky_pick_place pick_place --pick 0.48 -0.12 0.10 --place-in-basket
```

The demo checks that the robot has an open basket, picks up the cube and
plans a path above the opening. It lowers the cube into the deep compartment,
opens the fingers parallel to the divider just above the floor and retreats vertically. For the 4 cm cube,
the expected resting center is about **(-0.65, 0.05, -0.13) m** in
`arm_link_base`. In the default Gazebo world this is **(-0.469, 0.050, 0.266) m**.

### Continue with a cube already held

If a carry or descent fails while the simulator still holds the cube, wait for
motion to stop and give a corrected destination in the same simulation.

```bash
ros2 run hsky_pick_place pick_place --resume-place --place 0.48 0.12 0.10
# Use this command instead for the open basket.
ros2 run hsky_pick_place pick_place --resume-place --place-in-basket
```

The client reads the box attached to `tool0`, checks its dimensions and uses
its measured offset from the tool to compute the release pose. Omit `--size`
to use the attached cube's size. An explicit conflicting size stops the task
before motion. A held cube still over the table first clears the measured
table by the requested lift distance. The basket approach uses the rim height.
A cube already at transport height continues from the carry step. A tabletop
resume uses Cartesian planning and trajectory execution. A basket resume also
uses the MoveGroup action to reach the rim.

If the simulator and MoveIt disagree about the grasp, the client stops before
motion. Inspect the cube and attachment before retrying. To reset the scene,
restart the simulation and MoveIt together, then use a fresh `--pick` command.

If an action times out, the CLI reports the action name and goal UUID. When it
reports **execution state unknown**, use the following command in a sourced
terminal. It requires `ros-humble-ros2topic`, included in the install command
above. Replace both example values with those from the failed command.

```bash
action=/husky/gripper_controller/gripper_cmd
goal=12345678-1234-4321-8123-123456789abc
ros2 topic echo "${action}/_action/status" action_msgs/msg/GoalStatusArray \
  --no-daemon --qos-profile action_status_default --flow-style --once \
  --filter "any(bytes(s.goal_info.goal_id.uuid).hex() == '${goal//-/}' and s.status in (4, 5, 6) for s in m.status_list)"
```

The command waits for an array containing a terminal status for that exact UUID.
Status 4 is succeeded, 5 is canceled and 6 is aborted. If the server has already
discarded the goal, the query may remain silent. Verify the controller has stopped
before starting another task.

Stop the simulation with Ctrl+C in the launch terminal. On Humble/Fortress
the launch keeps the arm trajectory manager's controller plugin and Gazebo's
gripper controller plugin loaded until their ROS callbacks have been destroyed.
On headless WSL with software rendering, Fortress occasionally stalls during
shutdown. This has happened with the wrist camera enabled and with both cameras
disabled. The launch log then reports SIGKILL (exit -9). Wait for the launch
to finish and check that its simulator process has exited before restarting.

### Files used by the experiment

The operator starts [the demo launch](launch/pick_place_sim.launch.py) and then
invokes the [task](hsky_pick_place/cli.py) in a second shell.

| Caller | What it uses |
| --- | --- |
| Demo launch | [Fortress bringup](../hsky_gazebo/launch/fortress_united.launch.py), [tabletop world](../hsky_gazebo/worlds/pick_place.sdf), [xArm6 tabletop dynamics](../hsky_description/urdf/config/xarm6/dynamics/default.yaml), [MoveIt launch](../hsky_moveit_config/launch/move_group.launch.py), and the [ROS–Gazebo bridge](../hsky_gazebo/src/attacher.cpp). |
| Fortress bringup | The [default Gazebo profile](../hsky_gazebo/config/profiles/default_sim.yaml) selects the [unified robot model](../hsky_description/urdf/hsky_unified.urdf.xacro) and [calibrated controllers](../hsky_description/urdf/config/controllers/calibrated_gazebo.yaml). The world loads the [grasp plugin](../hsky_gazebo/src/link_plugin.cpp). |
| MoveIt launch | The platform's published robot description, [SRDF](../hsky_moveit_config/config/hsky.srdf.xacro), the [pick task owner](../hsky_moveit_config/scripts/pick_task_owner), and [planning and controller parameters](../hsky_moveit_config/config/move_group.yaml). |
| Task executable | The [task claim service](../hsky_moveit_config/srv/ClaimPickTask.srv), the platform's published robot description for basket placement, MoveIt planning, scene and trajectory interfaces, the gripper action, and the bridge's [scene observation](../hsky_sim_interfaces/srv/ObservePickScene.srv) and [grasp](../hsky_gazebo/srv/LinkCmd.srv) services. |

The [interactive file dependency graph](../../../../documentation/system_architecture.html#files)
also links the demo to the platform bringup.

## Acknowledgments

[Chen Jun](https://github.com/tequila3unset) developed the original MoveIt 2
demo for tabletop picking and basket placement as a student assistant at TUM.
[Panagiotis Petropoulakis](https://github.com/PetropoulakisPanagiotis) maintains
this package. The [MIT license](LICENSE) covers original project code.
