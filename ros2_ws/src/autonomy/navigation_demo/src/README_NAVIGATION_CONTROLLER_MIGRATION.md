# Navigation controller interfaces

Both controllers run as `navigation_controller`. When migrating existing ROS 2
launch files, remaps or subscriptions, replace the `adaptive_pure_pursuit/`
prefix with `navigation_controller/`. There are no legacy aliases. The Python
module names and installed RViz plugin class ID remain unchanged.

## Common ROS 2 interfaces

The table lists the default names relative to the robot namespace.
Names grouped in one row share the `navigation_controller/` prefix. With
`/husky` the START service is `/husky/navigation_controller/start`.

| Relative name | Purpose | Type / QoS |
| --- | --- | --- |
| `navigation_controller/start` | Enable execution gate | `std_srvs/srv/Trigger` |
| `navigation_controller/stop` | Disable execution gate | `std_srvs/srv/Trigger` |
| `navigation_controller/backend` | Selected algorithm `adaptive_pure_pursuit` or `nonlinear_pose` | `std_msgs/msg/String` (reliable, transient-local) |
| `navigation_controller/state` | Execution state | `std_msgs/msg/String` (reliable, transient-local) |
| `navigation_controller/enabled` | Controller armed/enabled | `std_msgs/msg/Bool` (reliable, transient-local) |
| `navigation_controller/completion` | Session/plan completion feedback | `navigation_demo/msg/ControllerCompletion` |
| `navigation_controller/tracking_error`, `tracking_error_peak`, `tracking_error_limit` | XY error diagnostics (m) | `std_msgs/msg/Float64` |
| `navigation_controller/tracking_yaw_error`, `tracking_yaw_error_peak` | Planned physical-body-yaw error (radians) | `std_msgs/msg/Float64` |
| `navigation_controller/tracking_slowdown_active` | Speed slowdown flag | `std_msgs/msg/Bool` |
| `navigation_controller/terminal_recovery_status` | Bounded terminal recovery status | `std_msgs/msg/String` |
| `navigation_controller/terminal_replan_request`, `general_replan_request` | Controller-to-manager replan requests | `std_msgs/msg/UInt64` (volatile) |
| `navigation_controller/cmd_vel_raw` | Controller output in limiter/full safety modes | `geometry_msgs/msg/Twist` |
| `navigation_controller/cmd_vel_collision_filtered` | Collision Monitor output in full safety mode | `geometry_msgs/msg/Twist` |
| `navigation_controller/cmd_vel` | Final autonomous velocity source for command arbiter | `geometry_msgs/msg/Twist` |

The controller consumes [GlobalPlan](msg/GlobalPlan.msg) on
`navigation/global_plan`. This carries the manager session ID, plan ID and
path in one message. The `navigation/global_path` mirror serves RViz.
[ControllerCompletion](msg/ControllerCompletion.msg) returns both IDs and an
estimated final error on success. Use a single controller and verify the
[command chain](../README.md#map-and-command-routing) before enabling motion.

## RViz and launch configuration

The [Navigation Controller panel](src/adaptive_pure_pursuit_panel.cpp)
retains the plugin ID `navigation_demo/AdaptivePurePursuitPanel`. It shows
**Unknown** until backend status arrives, then **Adaptive Pure Pursuit**
or **Nonlinear Pose Tracking**. If launching RViz independently, use the
same ROS namespace as the controller.

In [navigation_bringup.yaml](config/navigation_bringup.yaml) replace
`bringup.start.adaptive_pure_pursuit` with `bringup.start.controller` and
`bringup.logging.adaptive_pure_pursuit` with `bringup.logging.controller`.
The process switch is distinct from `bringup.controller.enabled_at_startup`,
which defaults to false. Use `bringup.interfaces` to override shared goal,
plan, path, start or stop names.

## Verify the ROS graph

Follow the [simulation procedure](../README.md#plan-in-simulation) and
relaunch navigation with `start_controller:=true safety_mode:=full`.
In another terminal at the repository root with the same ROS domain, run

```bash
source documentation/scripts/source_repos.sh --backend gazebo --with-navigation
ros2 topic echo --once --qos-durability transient_local /husky/navigation_controller/backend
ros2 topic info /husky/navigation_controller/state
ros2 service type /husky/navigation_controller/start
ros2 service type /husky/navigation_controller/stop
ros2 topic info -v /husky/navigation_controller/cmd_vel
```

Confirm the backend, feedback and replan topics, one final velocity publisher
and the expected command arbiter subscription. START requires an accepted
target and fresh TF, plus fresh odometry with both supplied profiles.
Check Start and Stop in simulation. The controller gate cannot replace an
independent robot stop.

The [offline interface tests](test/test_navigation_controller_interface_without_ros.py)
check names, configuration and source wiring. Live validation still requires
a ROS 2 Humble build, RViz, DDS and checks of actual command routing.
