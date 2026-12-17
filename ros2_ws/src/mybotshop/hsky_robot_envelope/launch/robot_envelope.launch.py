#!/usr/bin/env python3
"""Visualize the shared static HSKY robot envelope in simulation.

Geometry lives in hsky_robot_envelope/config/robot_envelope.yaml.
The launch argument use_sim_time selects the clock.
"""

from __future__ import annotations

from pathlib import Path

from hsky_robot_envelope import load_envelope
from ament_index_python.packages import get_package_share_directory
from hsky_common.launch_inputs import resolve_platform_file
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context):
    namespace = LaunchConfiguration("namespace").perform(context)
    config_file = resolve_platform_file(LaunchConfiguration("config_file").perform(context), "config_file")
    clock = LaunchConfiguration("use_sim_time").perform(context).strip().lower()
    if clock not in {"auto", "true", "false"}:
        raise RuntimeError(f"use_sim_time must be auto/true/false, got {clock!r}")
    use_sim_time = clock != "false"

    envelope = load_envelope(config_file)
    viz = envelope.visualization
    nominal = envelope.bounds_3d()
    margin = envelope.bounds_3d("self_filter")
    planning = envelope.bounds_2d("planning")
    parameters = {
        "use_sim_time": use_sim_time,
        "frame_id": envelope.frame_id,
        "planning_footprint_topic": envelope.planning_footprint_topic,
        **{f"nominal_{axis}": value for axis, value in nominal.as_dict().items()},
        **{f"margin_{axis}": value for axis, value in margin.as_dict().items()},
        **{f"planning_{axis}": value for axis, value in planning.items()},
    }
    # The publisher declares the defaults for optional visualization settings.
    for name in ("nominal_box_topic", "margin_box_topic", "nominal_footprint_topic", "margin_footprint_topic"):
        if name in viz:
            parameters[name] = str(viz[name])
    for name in ("footprint_z", "publish_rate_hz"):
        if name in viz:
            parameters[name] = float(viz[name])
    for label in ("nominal", "margin"):
        color = dict(viz.get(f"{label}_color", {}))
        for channel in ("red", "green", "blue", "alpha"):
            if channel in color:
                parameters[f"{label}_{channel}"] = float(color[channel])

    actions = []
    for label, box in (("nominal", nominal), ("self-filter", margin)):
        actions.append(LogInfo(msg=(
            f"Shared {label} robot envelope: x[{box.xmin:.3f},{box.xmax:.3f}] "
            f"y[{box.ymin:.3f},{box.ymax:.3f}] z[{box.zmin:.3f},{box.zmax:.3f}] m"
        )))
    actions.append(LogInfo(msg=f"Planning footprint x[{planning['xmin']:.3f},{planning['xmax']:.3f}] "
                               f"y[{planning['ymin']:.3f},{planning['ymax']:.3f}] m"))
    actions.append(Node(
        package="hsky_robot_envelope", executable="static_robot_envelope.py", name="static_robot_envelope",
        namespace=namespace, output="screen", parameters=[parameters],
    ))
    return actions


def generate_launch_description() -> LaunchDescription:
    config = Path(get_package_share_directory("hsky_robot_envelope")) / "config/robot_envelope.yaml"
    return LaunchDescription([
        DeclareLaunchArgument(
            "mode",
            default_value="sim",
            choices=["sim"],
            description="Simulation mode shared by Gazebo and MuJoCo.",
        ),
        DeclareLaunchArgument(
            "namespace",
            default_value="/husky",
            description="Robot namespace.",
        ),
        DeclareLaunchArgument(
            "config_file",
            default_value=str(config),
            description="Shared robot-envelope YAML.",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="auto",
            choices=["auto", "true", "false"],
            description="Use simulation time by default or false for the system clock.",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
