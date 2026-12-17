#!/usr/bin/env python3
"""Launch selected navigation controller with selectable downstream safety chaining."""

from __future__ import annotations

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from hsky_common.launch_inputs import resolve_platform_file
from navigation_demo.launch_inputs import (
    launch_bool, require_topic, resolve_node_settings, resolve_safety_mode, use_sim_clock,
)
from hsky_robot_envelope import load_envelope
from hsky_self_filtering_ros.topic_contract import ros_parameter_overrides, shared_topic
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.launch_description_sources.python_launch_file_utilities import (
    load_python_launch_file_as_module,
)
from launch_ros.actions import Node
from rclpy.expand_topic_name import expand_topic_name

AUTO = "__config__"
DEFAULT_RAW_CMD_VEL = "navigation_controller/cmd_vel_raw"
DEFAULT_COLLISION_FILTERED_CMD_VEL = (
    "navigation_controller/cmd_vel_collision_filtered"
)
DEFAULT_SAFE_CMD_VEL = "navigation_controller/cmd_vel"


def launch_navigation_controller(arguments, *, controller_params=None, envelope=None):
    """Build tracking and Safety using the effective controller settings and envelope."""
    arguments = {"cmd_vel_topic": AUTO, "odom_topic": AUTO, **arguments}
    package_share = Path(get_package_share_directory("navigation_demo"))

    mode, ns, tf_remaps = resolve_node_settings(arguments)

    controller_backend = arguments["controller_backend"].strip().lower()
    if controller_backend not in {"adaptive_pure_pursuit", "nonlinear_pose"}:
        raise RuntimeError("controller_backend must be adaptive_pure_pursuit or nonlinear_pose")
    config_file_arg = arguments["config_file"].strip()
    default_config = package_share / "config" / (
        "nonlinear_pose_tracker.yaml" if controller_backend == "nonlinear_pose"
        else "adaptive_pure_pursuit.yaml"
    )
    config_file = Path(resolve_platform_file(config_file_arg or str(default_config), "Controller config"))

    if controller_params is None:
        controller_params = ros_parameter_overrides(
            config_file, "navigation_controller", ns
        )
    enable_robot_trajectory_tracker = controller_params.get("enable_robot_trajectory_tracker", True)
    if not isinstance(enable_robot_trajectory_tracker, bool):
        raise RuntimeError(f"enable_robot_trajectory_tracker must be boolean in {config_file}")

    use_sim_time = use_sim_clock(arguments, mode)
    safety_mode = resolve_safety_mode(arguments["safety_mode"], mode)
    use_release_limiter = safety_mode in {"limiter", "full"}

    overrides = {
        "is_sim": mode == "sim",
        "use_sim_time": use_sim_time,
    }
    for name in ("global_plan_topic", "start_service", "stop_service", "odom_topic"):
        value = arguments[name].strip()
        if value != AUTO:
            overrides[name] = value

    # Direct publishes the final command. Downstream modes route the controller
    # through a shared raw topic, then publish the same final command endpoint.
    cmd_vel_arg = arguments["cmd_vel_topic"].strip()
    final_arg = arguments["final_cmd_vel_topic"].strip()
    if final_arg == AUTO:
        final_arg_value = controller_params.get("cmd_vel_topic", DEFAULT_SAFE_CMD_VEL)
        if not use_release_limiter and cmd_vel_arg != AUTO:
            final_arg_value = cmd_vel_arg
    else:
        final_arg_value = final_arg
    final_topic = shared_topic(final_arg_value, "final_cmd_vel_topic")
    if use_release_limiter:
        raw_topic = arguments["raw_cmd_vel_topic"].strip() if cmd_vel_arg == AUTO else cmd_vel_arg
        controller_cmd_vel_topic = shared_topic(raw_topic, "raw_cmd_vel_topic")
    elif cmd_vel_arg == AUTO:
        controller_cmd_vel_topic = final_topic
    else:
        controller_cmd_vel_topic = shared_topic(cmd_vel_arg, "cmd_vel_topic")
        if final_arg != AUTO:
            absolute_ns = f"/{ns}"
            if expand_topic_name(controller_cmd_vel_topic, "navigation_controller", absolute_ns) != (
                expand_topic_name(final_topic, "navigation_controller", absolute_ns)
            ):
                raise RuntimeError("In direct mode cmd_vel_topic and final_cmd_vel_topic must agree")
    overrides["cmd_vel_topic"] = controller_cmd_vel_topic

    enabled_at_startup = arguments["enabled_at_startup"]
    if enabled_at_startup != AUTO:
        overrides["enabled_at_startup"] = launch_bool(
            enabled_at_startup, "enabled_at_startup"
        )

    # Parent passes the same shared hard footprint; standalone launch must
    # not fall back to stale hard-coded YAML dimensions.
    geometry_config = arguments["robot_envelope_config_file"].strip()
    if envelope is None:
        envelope = load_envelope(
            resolve_platform_file(geometry_config, "robot_envelope_config_file")
            if geometry_config else None
        )
    rect = envelope.footprint_rectangle("planning")
    overrides.update({
        "rotation_footprint_front": rect.front,
        "rotation_footprint_rear": rect.rear,
        "rotation_footprint_half_width": rect.half_width,
    })
    for parameter in (
        "rotation_grid_topic", "rotation_footprint_front",
        "rotation_footprint_rear", "rotation_footprint_half_width",
        "rotation_occupancy_threshold", "rotation_unknown_is_obstacle",
    ):
        raw = arguments[parameter].strip()
        if raw != AUTO:
            if parameter.endswith("topic"):
                overrides[parameter] = require_topic(raw, parameter)
            elif parameter.endswith("is_obstacle"):
                overrides[parameter] = launch_bool(raw, parameter)
            elif parameter.endswith("threshold"):
                overrides[parameter] = int(raw)
            else:
                configured = float(raw)
                if parameter.startswith("rotation_footprint_") and abs(
                    configured - overrides[parameter]
                ) > 1e-6:
                    raise RuntimeError(f"{parameter} differs from shared planning footprint")
                overrides[parameter] = configured

    if mode == "real":
        if not overrides.get("rotation_unknown_is_obstacle", True):
            raise RuntimeError("Real tracking requires rotation_unknown_is_obstacle=true")
        overrides["rotation_unknown_is_obstacle"] = True

    controller = Node(
        package="navigation_demo",
        executable=("nonlinear_pose_tracker.py" if controller_backend == "nonlinear_pose"
                    else "adaptive_pure_pursuit.py"),
        name="navigation_controller",
        namespace=ns,
        output="screen",
        emulate_tty=True,
        parameters=[str(config_file), overrides],
        remappings=tf_remaps,
        arguments=[
            "--ros-args",
            "--log-level",
            arguments["log_level"],
        ],
    )

    actions = [controller]

    if enable_robot_trajectory_tracker:
        trajectory_config = package_share / "config" / "robot_trajectory.yaml"
        if not trajectory_config.is_file():
            raise RuntimeError(
                f"Robot trajectory tracker config does not exist: {trajectory_config}"
            )

        robot_trajectory_tracker = Node(
            package="navigation_demo",
            executable="robot_trajectory.py",
            name="robot_trajectory_tracker",
            namespace=ns,
            output="screen",
            emulate_tty=True,
            parameters=[
                str(trajectory_config),
                {
                    "use_sim_time": use_sim_time,
                    "global_plan_topic": overrides.get(
                        "global_plan_topic",
                        controller_params.get("global_plan_topic", "navigation/global_plan"),
                    ),
                },
            ],
            remappings=tf_remaps,
            arguments=[
                "--ros-args",
                "--log-level",
                arguments["log_level"],
            ],
        )
        actions.append(robot_trajectory_tracker)
        print(
            "[navigation_demo] Robot trajectory tracker: ENABLED -- config:",
            trajectory_config,
        )
    else:
        print("[navigation_demo] Robot trajectory tracker: DISABLED by controller YAML")

    if use_release_limiter:
        safety_launch = load_python_launch_file_as_module(
            str(package_share / "launch" / "collision_monitor.launch.py")
        )
        actions[0:0] = safety_launch.launch_collision_safety(
            {
                "mode": mode,
                "namespace": ns,
                "use_namespace": arguments["use_namespace"],
                "use_namespaced_tf": arguments["use_namespaced_tf"],
                "use_sim_time": "true" if use_sim_time else "false",
                "safety_mode": safety_mode,
                "robot_envelope_config_file": geometry_config,
                "controller_config_file": str(config_file),
                "protective_hold_topic": arguments["protective_hold_topic"],
                "protective_hold_timeout": arguments["protective_hold_timeout"],
                "config_file": arguments.get("collision_monitor_config", ""),
                "release_limiter_config": arguments.get("release_limiter_config", ""),
                "pointcloud_topic": arguments["collision_monitor_pointcloud_topic"],
                "footprint_topic": arguments["collision_monitor_footprint_topic"],
                "cmd_vel_in_topic": controller_cmd_vel_topic,
                "collision_monitor_cmd_vel_out_topic": arguments["collision_filtered_cmd_vel_topic"],
                "cmd_vel_out_topic": final_topic,
                "log_level": arguments["collision_monitor_log_level"],
                "release_limiter_log_level": arguments["release_limiter_log_level"],
            },
            controller_params=controller_params,
            envelope=envelope,
        )

    print("[navigation_demo] Controller backend:", controller_backend)
    print("[navigation_demo] Controller config:", config_file)
    print("[navigation_demo] Controller namespace:", f"/{ns}")
    for name in ("start_service", "stop_service"):
        default = "navigation_controller/" + name.removesuffix("_service")
        selected_name = overrides.get(name, controller_params.get(name, default))
        print(f"[navigation_demo] {name}:", selected_name)
    return actions


def _launch_setup(context: LaunchContext):
    return launch_navigation_controller(context.launch_configurations)


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_envelope_config_file", default_value="",
                description="Optional shared static robot envelope YAML override.",
            ),
            DeclareLaunchArgument(
                "mode",
                default_value="sim",
                choices=["sim", "real"],
                description="Runtime mode; selected backend has its own YAML config.",
            ),
            DeclareLaunchArgument(
                "namespace",
                default_value="husky",
                description="Robot namespace, with or without a leading slash.",
            ),
            DeclareLaunchArgument(
                "use_namespace",
                default_value="true",
                choices=["true", "false"],
                description="Place the controller and relative interfaces in namespace.",
            ),
            DeclareLaunchArgument(
                "use_namespaced_tf",
                default_value="true",
                choices=["true", "false"],
                description="Remap /tf and /tf_static to namespace-relative topics.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="auto",
                choices=["auto", "true", "false"],
                description="Use mode to select simulation time when set to auto.",
            ),
            *[
                DeclareLaunchArgument(
                    name, default_value=AUTO,
                    description="Override the live grid / manager-aligned footprint",
                ) for name in (
                    "rotation_grid_topic", "rotation_footprint_front",
                    "rotation_footprint_rear", "rotation_footprint_half_width",
                    "rotation_occupancy_threshold", "rotation_unknown_is_obstacle",
                )
            ],
            DeclareLaunchArgument(
                "controller_backend",
                default_value="adaptive_pure_pursuit",
                choices=["adaptive_pure_pursuit", "nonlinear_pose"],
                description="Select Pure Pursuit or custom nonlinear pose tracking; one instance only.",
            ),
            DeclareLaunchArgument(
                "config_file",
                default_value="",
                description="Optional YAML file overriding the shared controller config.",
            ),
            DeclareLaunchArgument(
                "enabled_at_startup",
                default_value=AUTO,
                choices=[AUTO, "true", "false"],
                description="Override the YAML manual-start gate.",
            ),
            DeclareLaunchArgument(
                "global_plan_topic",
                default_value=AUTO,
                description="Override the navigation_demo/GlobalPlan input topic.",
            ),
            DeclareLaunchArgument("start_service", default_value=AUTO),
            DeclareLaunchArgument("stop_service", default_value=AUTO),
            DeclareLaunchArgument("protective_hold_topic", default_value=""),
            DeclareLaunchArgument("protective_hold_timeout", default_value=""),
            DeclareLaunchArgument(
                "odom_topic",
                default_value=AUTO,
                description="Override the odometry input topic.",
            ),
            DeclareLaunchArgument(
                "cmd_vel_topic",
                default_value=AUTO,
                description=(
                    "Override controller Twist output. In direct mode this is the final "
                    "controller output; in limiter/full modes it is the raw "
                    "safety-chain input."
                ),
            ),
            DeclareLaunchArgument(
                "safety_mode",
                default_value="auto",
                choices=["auto", "direct", "limiter", "full"],
                description=(
                    "Auto selects direct in simulation. "
                    "Velocity chain: direct = controller only; limiter = controller -> release "
                    "limiter; full = controller -> Collision Monitor -> release limiter."
                ),
            ),
            DeclareLaunchArgument(
                "collision_monitor_config",
                default_value="",
                description="Optional Collision Monitor params YAML.",
            ),
            DeclareLaunchArgument(
                "release_limiter_config",
                default_value="",
                description="Optional one-sided safety release limiter params YAML.",
            ),
            DeclareLaunchArgument(
                "collision_monitor_pointcloud_topic",
                default_value="",
                description=(
                    "Live PointCloud2 used for immediate collision checking. "
                    "Default is filtered Ouster+Hokuyo fusion."
                ),
            ),
            DeclareLaunchArgument(
                "collision_monitor_footprint_topic",
                default_value="",
                description="Optional Approach footprint topic override. Empty uses the monitor YAML override or shared envelope.",
            ),
            DeclareLaunchArgument(
                "raw_cmd_vel_topic",
                default_value=DEFAULT_RAW_CMD_VEL,
                description=(
                    "Raw controller Twist used as the safety-chain input in limiter/full modes."
                ),
            ),
            DeclareLaunchArgument(
                "collision_filtered_cmd_vel_topic",
                default_value=DEFAULT_COLLISION_FILTERED_CMD_VEL,
                description="Collision Monitor Twist output used in full mode.",
            ),
            DeclareLaunchArgument(
                "final_cmd_vel_topic",
                default_value=AUTO,
                description=(
                    "Shared final autonomous Twist for Direct, Limiter and Full. "
                    "__config__ takes the name from the controller YAML."
                ),
            ),
            DeclareLaunchArgument(
                "log_level",
                default_value="info",
                choices=["debug", "info", "warn", "error", "fatal"],
                description="ROS log level for the controller node.",
            ),
            DeclareLaunchArgument(
                "collision_monitor_log_level",
                default_value="info",
                choices=["debug", "info", "warn", "error", "fatal"],
                description="ROS log level for Collision Monitor.",
            ),
            DeclareLaunchArgument(
                "release_limiter_log_level",
                default_value="info",
                choices=["debug", "info", "warn", "error", "fatal"],
                description="ROS log level for the one-sided safety release limiter.",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
