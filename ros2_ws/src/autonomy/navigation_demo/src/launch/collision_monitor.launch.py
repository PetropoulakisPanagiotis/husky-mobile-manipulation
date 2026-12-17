#!/usr/bin/env python3
"""Launch the downstream velocity safety stages.

This does not launch Nav2 planning/controller servers. The only functional Nav2
navigation component used here is nav2_collision_monitor; nav2_lifecycle_manager
is used only to configure/activate the lifecycle node automatically.
"""

from __future__ import annotations

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from hsky_common.launch_inputs import resolve_platform_file
from navigation_demo.launch_inputs import (
    require_topic, resolve_node_settings, use_sim_clock,
)
from hsky_robot_envelope import load_envelope
from hsky_self_filtering_ros.topic_contract import (
    obstacle_output_topic, ros_parameter_overrides, shared_topic,
)
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def _controller_acceleration_limits(controller_params: dict, config_file: Path) -> dict[str, float]:
    limits = {}
    for name in ("max_linear_acceleration", "max_angular_acceleration", "max_lateral_acceleration"):
        raw = controller_params.get(name)
        if isinstance(raw, bool) or not isinstance(raw, (int, float)) or not math.isfinite(raw) or raw <= 0:
            raise RuntimeError(f"{name} in {config_file} must be finite and > 0")
        limits[name] = float(raw)
    return limits


def _resolved_topic(topic: str, namespace: str, node_name: str) -> str:
    """Resolve absolute, relative, and private ROS topic names for comparison."""
    topic = topic.strip()
    if topic.startswith("~/"):
        topic = "/".join(
            part for part in (namespace, node_name, topic[2:]) if part
        )
    elif not topic.startswith("/"):
        topic = "/".join(part for part in (namespace, topic) if part)

    return "/" + "/".join(part for part in topic.split("/") if part)


def launch_collision_safety(arguments, *, controller_params=None, envelope=None):
    """Build the safety actions from parameters already read by this launch process."""
    package_share = Path(get_package_share_directory("navigation_demo"))

    mode, ns, tf_remaps = resolve_node_settings(arguments)
    use_sim_time = use_sim_clock(arguments, mode)
    safety_mode = arguments["safety_mode"]
    raw_topic = require_topic(
        arguments["cmd_vel_in_topic"].strip(),
        "cmd_vel_in_topic",
    )
    final_topic = shared_topic(
        arguments["cmd_vel_out_topic"].strip(),
        "cmd_vel_out_topic",
    )

    controller_config_arg = arguments["controller_config_file"].strip()
    controller_config = Path(resolve_platform_file(
        controller_config_arg or str(package_share / "config" / "adaptive_pure_pursuit.yaml"),
        "Controller config",
    ))
    if controller_params is None:
        controller_params = ros_parameter_overrides(controller_config, "navigation_controller", ns)
    acceleration_limits = _controller_acceleration_limits(controller_params, controller_config)

    limiter_config_arg = arguments["release_limiter_config"].strip()
    limiter_config = Path(resolve_platform_file(
        limiter_config_arg or str(package_share / "config" / "safety_release_limiter.yaml"),
        "Safety release limiter config",
    ))

    # Start in the limiter-only layout. In full mode the monitor is the first
    # receiver, and its output becomes the limiter's input.
    actions = []
    obstacle_health = {"obstacle_cloud_topic": ""}
    limiter_input = raw_topic
    output = _resolved_topic(final_topic, ns, "safety_release_limiter")
    if safety_mode == "full":
        config_arg = arguments["config_file"].strip()
        collision_config = Path(resolve_platform_file(
            config_arg or str(package_share / "config" / "collision_monitor.yaml"),
            "Collision Monitor config",
        ))

        pointcloud_topic = obstacle_output_topic("", ns, arguments["pointcloud_topic"].strip())
        footprint_override = arguments["footprint_topic"].strip()
        limiter_input = require_topic(
            arguments["collision_monitor_cmd_vel_out_topic"].strip(),
            "collision_monitor_cmd_vel_out_topic",
        )
        monitor_input = _resolved_topic(raw_topic, ns, "collision_monitor")
        monitor_output = _resolved_topic(limiter_input, ns, "collision_monitor")
        if monitor_output != _resolved_topic(limiter_input, ns, "safety_release_limiter"):
            raise RuntimeError(
                "Collision Monitor output and limiter input must resolve to the same topic. "
                "Do not use a private '~/...' name to connect the two nodes."
            )
        if len({monitor_input, monitor_output, output}) != 3:
            raise RuntimeError("Raw, Collision-Monitor-filtered, and final cmd_vel topics must be distinct")

        geometry_config = arguments["robot_envelope_config_file"].strip()
        if envelope is None:
            envelope = load_envelope(
                resolve_platform_file(geometry_config, "robot_envelope_config_file")
                if geometry_config else None
            )
        monitor_params = ros_parameter_overrides(collision_config, "collision_monitor", ns)
        footprint_topic = shared_topic(
            footprint_override or monitor_params.get(
                "FootprintApproach.footprint_topic", envelope.planning_footprint_topic
            ),
            "footprint_topic",
        )
        if (
            "fused_lidar" not in monitor_params.get("observation_sources", [])
            or monitor_params.get("fused_lidar.type") != "pointcloud"
            or not monitor_params.get("fused_lidar.enabled", True)
        ):
            raise RuntimeError("Full Safety requires the enabled fused_lidar PointCloud2 source")
        source_timeout = monitor_params.get("source_timeout", 0.50)
        if (
            isinstance(source_timeout, bool) or not isinstance(source_timeout, (int, float))
            or not math.isfinite(source_timeout) or source_timeout <= 0
        ):
            raise RuntimeError("Full Safety source_timeout must be finite and greater than zero")
        base_frame = monitor_params.get("base_frame_id", envelope.frame_id)
        odom_frame = monitor_params.get("odom_frame_id", "odom")
        base_shift = monitor_params.get("base_shift_correction", True)
        obstacle_health = {
            "obstacle_cloud_topic": pointcloud_topic,
            "obstacle_source_timeout": float(source_timeout),
            "obstacle_base_frame": base_frame,
            "obstacle_odom_frame": odom_frame,
            "obstacle_base_shift_correction": base_shift,
        }
        monitor_overrides = {
            "use_sim_time": use_sim_time,
            "fused_lidar.topic": pointcloud_topic,
            "source_timeout": float(source_timeout),
            "base_frame_id": base_frame,
            "odom_frame_id": odom_frame,
            "base_shift_correction": base_shift,
            "StopZone.points": envelope.stop_zone_points(),
            "FootprintApproach.footprint_topic": footprint_topic,
            "cmd_vel_in_topic": raw_topic,
            "cmd_vel_out_topic": limiter_input,
        }
        actions.append(Node(
            package="nav2_collision_monitor",
            executable="collision_monitor",
            name="collision_monitor",
            namespace=ns,
            output="screen",
            emulate_tty=True,
            parameters=[str(collision_config), monitor_overrides],
            remappings=tf_remaps,
            arguments=["--ros-args", "--log-level", arguments["log_level"]],
        ))
        actions.append(Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_collision_monitor",
            namespace=ns,
            output="screen",
            emulate_tty=True,
            parameters=[{
                "use_sim_time": use_sim_time,
                "autostart": True,
                "node_names": ["collision_monitor"],
            }],
        ))
        print("[navigation_demo] Collision source PointCloud2:", pointcloud_topic)
    elif _resolved_topic(limiter_input, ns, "safety_release_limiter") == output:
        raise RuntimeError("Raw controller cmd_vel and final cmd_vel must resolve to distinct topics")

    hold_overrides = {}
    hold_topic = arguments["protective_hold_topic"].strip()
    if hold_topic:
        hold_overrides = {
            "protective_hold_enabled": True,
            "protective_hold_topic": shared_topic(hold_topic, "protective_hold_topic"),
        }
    hold_timeout = arguments["protective_hold_timeout"].strip()
    if hold_timeout:
        hold_overrides["protective_hold_timeout"] = float(hold_timeout)

    actions.append(Node(
        package="navigation_demo",
        executable="safety_release_limiter.py",
        name="safety_release_limiter",
        namespace=ns,
        output="screen",
        emulate_tty=True,
        parameters=[
            str(limiter_config),
            {
                "use_sim_time": use_sim_time,
                "input_topic": limiter_input,
                "output_topic": final_topic,
                **acceleration_limits,
                **hold_overrides,
                **obstacle_health,
            },
        ],
        arguments=["--ros-args", "--log-level", arguments["release_limiter_log_level"]],
        remappings=tf_remaps if safety_mode == "full" else [],
    ))
    print("[navigation_demo] Safety limiter configuration:", limiter_config)
    print("[navigation_demo] Safety acceleration limits sourced from:", controller_config)
    print("[navigation_demo] Safety limiter topics:", limiter_input, "->", final_topic)
    return actions


def _launch_setup(context: LaunchContext):
    return launch_collision_safety(context.launch_configurations)


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_envelope_config_file", default_value="",
                description="Optional shared static robot envelope YAML override.",
            ),
            DeclareLaunchArgument(
                "mode", default_value="sim", choices=["sim", "real"]
            ),
            DeclareLaunchArgument("namespace", default_value="husky"),
            DeclareLaunchArgument(
                "use_namespace", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "use_namespaced_tf", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="auto",
                choices=["auto", "true", "false"],
            ),
            DeclareLaunchArgument(
                "safety_mode", default_value="full", choices=["limiter", "full"],
                description="Launch the release limiter alone or with Collision Monitor.",
            ),
            DeclareLaunchArgument(
                "config_file",
                default_value="",
                description="Optional Collision Monitor params YAML.",
            ),
            DeclareLaunchArgument(
                "release_limiter_config",
                default_value="",
                description="Optional one-sided safety release limiter params YAML.",
            ),
            DeclareLaunchArgument(
                "controller_config_file",
                default_value="",
                description=(
                    "Controller params YAML used as the single source "
                    "for max_linear_acceleration/max_angular_acceleration."
                ),
            ),
            DeclareLaunchArgument(
                "pointcloud_topic",
                default_value="",
                description="PointCloud2 used for immediate collision checking.",
            ),
            DeclareLaunchArgument(
                "footprint_topic",
                default_value="",
                description="Approach footprint topic override. Empty uses the monitor YAML override or shared envelope.",
            ),
            DeclareLaunchArgument(
                "cmd_vel_in_topic",
                default_value="navigation_controller/cmd_vel_raw",
                description="Raw controller Twist entering Collision Monitor.",
            ),
            DeclareLaunchArgument(
                "collision_monitor_cmd_vel_out_topic",
                default_value="navigation_controller/cmd_vel_collision_filtered",
                description=(
                    "Collision-Monitor-filtered Twist entering the release limiter."
                ),
            ),
            DeclareLaunchArgument(
                "cmd_vel_out_topic",
                default_value="navigation_controller/cmd_vel",
                description="Final controlled-release Twist leaving the safety chain.",
            ),
            DeclareLaunchArgument(
                "protective_hold_topic",
                default_value="",
                description="Enable the release gate on the selected manager HOLD topic.",
            ),
            DeclareLaunchArgument(
                "protective_hold_timeout",
                default_value="",
                description="Manager HOLD heartbeat timeout in seconds.",
            ),
            DeclareLaunchArgument(
                "log_level",
                default_value="info",
                choices=["debug", "info", "warn", "error", "fatal"],
            ),
            DeclareLaunchArgument(
                "release_limiter_log_level",
                default_value="info",
                choices=["debug", "info", "warn", "error", "fatal"],
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
