#!/usr/bin/env python3
"""Thin Simple A* backend launch.

The planner is namespaced and uses the same TF/grid/service contract as the
top-level navigation_demo bringup. It intentionally owns no RViz, map server,
GlobalPlanManager, controller, or safety nodes.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml
from ament_index_python.packages import get_package_share_directory
from hsky_robot_envelope import load_envelope
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value: Any, name: str) -> bool:
    if isinstance(value, bool):
        return value
    text = str(value).strip().lower()
    if text in {"true", "1", "yes", "on"}:
        return True
    if text in {"false", "0", "no", "off"}:
        return False
    raise RuntimeError(f"{name} must be boolean, got {value!r}")


def _load_params(path: Path) -> dict[str, Any]:
    if not path.is_file():
        raise RuntimeError(f"Simple A* parameter file does not exist: {path}")
    with path.open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}

    node_section = data.get("simple_astar_planner_node")
    if not isinstance(node_section, dict):
        raise RuntimeError(
            f"{path} must contain 'simple_astar_planner_node:'"
        )
    params = node_section.get("ros__parameters")
    if not isinstance(params, dict):
        raise RuntimeError(
            f"{path} must contain simple_astar_planner_node.ros__parameters"
        )
    return dict(params)


def _resolved_topic(topic: str, namespace: str) -> str:
    text = topic.strip()
    if text.startswith("/"):
        return "/" + "/".join(p for p in text.split("/") if p)
    return "/" + "/".join(p for p in (namespace, text) if p)


def _setup(context):
    share = Path(get_package_share_directory("simple_astar_planner"))
    params_text = LaunchConfiguration("params_file").perform(context).strip()
    params_file = (
        Path(params_text).expanduser()
        if params_text
        else share / "config" / "simple_astar.yaml"
    )
    params = _load_params(params_file)
    geometry_config = LaunchConfiguration("robot_envelope_config_file").perform(context).strip()
    envelope = load_envelope(geometry_config or None)
    polygon = envelope.footprint_2d("planning")
    params["robot_model_shape2d_xs"] = [x for x, _ in polygon]
    params["robot_model_shape2d_ys"] = [y for _, y in polygon]
    if params.get("robot_frame", envelope.frame_id) != envelope.frame_id:
        raise RuntimeError("Simple A* robot_frame disagrees with envelope frame_id")

    use_namespace = _as_bool(
        LaunchConfiguration("use_namespace").perform(context),
        "use_namespace",
    )
    namespace = (
        LaunchConfiguration("namespace").perform(context).strip().strip("/")
        if use_namespace
        else ""
    )
    use_namespaced_tf = _as_bool(
        LaunchConfiguration("use_namespaced_tf").perform(context),
        "use_namespaced_tf",
    )

    sim_arg = LaunchConfiguration("use_sim_time").perform(context).strip().lower()
    if sim_arg == "auto":
        mode = LaunchConfiguration("mode").perform(context).strip().lower()
        if mode not in {"real", "sim"}:
            raise RuntimeError("mode must be 'real' or 'sim'")
        use_sim_time = mode == "sim"
    else:
        use_sim_time = _as_bool(sim_arg, "use_sim_time")

    grid_topic = LaunchConfiguration("grid_topic").perform(context).strip()
    if not grid_topic:
        raise RuntimeError(
            "Simple A* thin backend requires grid_topic from top-level bringup"
        )

    planner_service = LaunchConfiguration("planner_service").perform(context).strip()
    if not planner_service:
        planner_service = str(
            params.get(
                "planner_service",
                "simple_astar_planner_node/make_plan_to",
            )
        ).strip()
    if not planner_service:
        raise RuntimeError("Simple A* planner_service must not be empty")

    params["use_sim_time"] = use_sim_time
    params["grid_source"] = "octomap"
    params["octomap_grid_topic"] = grid_topic
    params["planner_service"] = planner_service

    tf_remaps: list[tuple[str, str]] = []
    if namespace and use_namespaced_tf:
        tf_remaps = [("/tf", "tf"), ("/tf_static", "tf_static")]

    print("[simple_astar] config:", params_file)
    print("[simple_astar] namespace:", f"/{namespace}" if namespace else "<none>")
    print("[simple_astar] grid:", _resolved_topic(grid_topic, namespace))
    print("[simple_astar] service:", _resolved_topic(planner_service, namespace))
    print("[simple_astar] footprint:", polygon)
    print("[simple_astar] shared infrastructure: EXTERNAL/TOP-LEVEL")

    return [
        Node(
            package="simple_astar_planner",
            executable="simple_astar_planner_node",
            name="simple_astar_planner_node",
            namespace=namespace,
            output="screen",
            parameters=[params],
            remappings=tf_remaps,
        )
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_envelope_config_file", default_value="",
                description="Optional shared static robot envelope YAML override.",
            ),
            DeclareLaunchArgument("mode", default_value="sim", choices=["real", "sim"]),
            DeclareLaunchArgument(
                "params_file",
                default_value="",
                description="Path to Simple A* planner YAML.",
            ),
            DeclareLaunchArgument("namespace", default_value="husky"),
            DeclareLaunchArgument(
                "use_namespace",
                default_value="true",
                choices=["true", "false", "True", "False"],
            ),
            DeclareLaunchArgument(
                "use_namespaced_tf",
                default_value="true",
                choices=["true", "false", "True", "False"],
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="auto",
                choices=["auto", "true", "false", "True", "False"],
            ),
            DeclareLaunchArgument(
                "grid_topic",
                default_value="",
                description="Authoritative planner OccupancyGrid owned by top-level bringup.",
            ),
            DeclareLaunchArgument(
                "planner_service",
                default_value="",
                description="Optional service-name override.",
            ),
            OpaqueFunction(function=_setup),
        ]
    )
