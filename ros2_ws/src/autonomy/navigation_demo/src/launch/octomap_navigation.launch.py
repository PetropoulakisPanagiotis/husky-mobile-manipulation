#!/usr/bin/env python3

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value: Any) -> bool:
    if isinstance(value, bool):
        return value
    text = str(value).strip().lower()
    if text in {"true", "1", "yes", "on"}:
        return True
    if text in {"false", "0", "no", "off"}:
        return False
    raise RuntimeError(f"Expected boolean value, got {value!r}")


def load_octomap_config(path: str | Path) -> tuple[Dict[str, Any], Dict[str, Any]]:
    p = Path(path)
    if not p.is_file():
        raise RuntimeError(f"OctoMap config file does not exist: {p}")
    with p.open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}
    topics = data.get("octomap")
    params = data.get("octomap_server")
    if not isinstance(topics, dict) or not isinstance(params, dict):
        raise RuntimeError(
            f"OctoMap config must contain 'octomap:' and 'octomap_server:' mappings: {p}"
        )
    return dict(topics), dict(params)


def _resolved_topic(topic: str, namespace: str) -> str:
    topic = topic.strip()
    if topic.startswith("/"):
        return topic
    return f"/{namespace}/{topic}" if namespace else f"/{topic}"


def _launch_setup(context, *args, **kwargs):
    del args, kwargs

    package_share = Path(get_package_share_directory("navigation_demo"))
    mode = LaunchConfiguration("mode").perform(context).strip().lower()
    if mode not in {"sim", "real"}:
        raise RuntimeError("mode must be sim or real")

    config_file = LaunchConfiguration("config_file").perform(context).strip()
    if not config_file:
        config_file = str(package_share / "config" / "octomap_config.yaml")

    topics, params = load_octomap_config(config_file)

    use_namespace = _as_bool(LaunchConfiguration("use_namespace").perform(context))
    namespace = LaunchConfiguration("namespace").perform(context).strip("/") if use_namespace else ""
    use_namespaced_tf = _as_bool(
        LaunchConfiguration("use_namespaced_tf").perform(context)
    )
    sim_time_arg = LaunchConfiguration("use_sim_time").perform(context).strip().lower()
    use_sim_time = mode == "sim" if sim_time_arg == "auto" else _as_bool(sim_time_arg)

    global_frame = LaunchConfiguration("global_frame").perform(context).strip()
    robot_frame = LaunchConfiguration("robot_frame").perform(context).strip()
    if not global_frame or not robot_frame:
        raise RuntimeError("global_frame and robot_frame must not be empty")
    if global_frame.startswith("/") or robot_frame.startswith("/"):
        raise RuntimeError("global_frame and robot_frame must not start with '/'")

    return [launch_octomap(
        config_file,
        topics,
        params,
        namespace=namespace,
        use_namespaced_tf=use_namespaced_tf,
        use_sim_time=use_sim_time,
        global_frame=global_frame,
        robot_frame=robot_frame,
        input_topic=LaunchConfiguration("input_topic").perform(context).strip(),
        projected_map_topic=LaunchConfiguration("projected_map_topic").perform(context).strip(),
    )]


def launch_octomap(
    config_file: str | Path,
    topics: Dict[str, Any],
    params: Dict[str, Any],
    *,
    namespace: str,
    use_namespaced_tf: bool,
    use_sim_time: bool,
    global_frame: str,
    robot_frame: str,
    input_topic: str,
    projected_map_topic: str,
) -> Node:
    input_topic = input_topic or str(
        topics.get("input_cloud_topic", "sensors/lidar/ouster/points_downsampled")
    ).strip()
    if not input_topic:
        raise RuntimeError("OctoMap input topic must not be empty")

    projected_map_topic = projected_map_topic or str(
        topics.get("projected_map_topic", "navigation/octomap/projected_map_raw")
    ).strip()
    if not projected_map_topic:
        raise RuntimeError("OctoMap projected map topic must not be empty")

    binary_map_topic = str(
        topics.get("binary_map_topic", "navigation/octomap/octomap_binary")
    ).strip()
    full_map_topic = str(
        topics.get("full_map_topic", "navigation/octomap/octomap_full")
    ).strip()
    occupied_centers_topic = str(
        topics.get("occupied_centers_topic", "navigation/octomap/occupied_centers")
    ).strip()
    occupied_cells_vis_topic = str(
        topics.get(
            "occupied_cells_vis_topic", "navigation/octomap/occupied_cells_vis_array"
        )
    ).strip()
    free_cells_vis_topic = str(
        topics.get("free_cells_vis_topic", "navigation/octomap/free_cells_vis_array")
    ).strip()

    tf_remaps = []
    if use_namespaced_tf and namespace:
        tf_remaps = [("/tf", "tf"), ("/tf_static", "tf_static")]

    node = Node(
        package="octomap_server",
        executable="octomap_server_node",
        name="octomap_server",
        namespace=namespace,
        output="screen",
        parameters=[
            params,
            {
                "use_sim_time": use_sim_time,
                "frame_id": global_frame,
                "base_frame_id": robot_frame,
            },
        ],
        remappings=[
            ("cloud_in", input_topic),
            ("projected_map", projected_map_topic),
            ("octomap_binary", binary_map_topic),
            ("octomap_full", full_map_topic),
            ("octomap_point_cloud_centers", occupied_centers_topic),
            ("occupied_cells_vis_array", occupied_cells_vis_topic),
            ("free_cells_vis_array", free_cells_vis_topic),
            *tf_remaps,
        ],
    )

    print("[navigation_demo] OctoMap config:", config_file)
    print("[navigation_demo] OctoMap input:", _resolved_topic(input_topic, namespace))
    print(
        "[navigation_demo] OctoMap raw projected grid:",
        _resolved_topic(projected_map_topic, namespace),
    )
    print(
        "[navigation_demo] OctoMap 3D occupied centers:",
        _resolved_topic(occupied_centers_topic, namespace),
    )

    return node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "mode", default_value="sim", choices=["sim", "real"],
                description="Runtime mode; used for AUTO use_sim_time.",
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
            DeclareLaunchArgument("global_frame", default_value="map"),
            DeclareLaunchArgument("robot_frame", default_value="base_footprint"),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="auto",
                choices=["auto", "true", "false", "True", "False"],
            ),
            DeclareLaunchArgument(
                "config_file",
                default_value="",
                description="Absolute OctoMap YAML; empty uses navigation_demo/config/octomap_config.yaml.",
            ),
            DeclareLaunchArgument(
                "input_topic",
                default_value="",
                description="Optional filtered PointCloud2 topic override.",
            ),
            DeclareLaunchArgument(
                "projected_map_topic",
                default_value="",
                description="Override the published raw OccupancyGrid topic.",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
