#!/usr/bin/env python3

# Copyright 2026 petropoulakis
#
# Use of this source code is governed by a BSD-style
# license that can be found in the LICENSE file or at
# https://developers.google.com/open-source/licenses/bsd

"""Launch filtered Ouster + Hokuyo PointCloud2 fusion with an explicit clock and parameter file."""

from __future__ import annotations

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from hsky_common.launch_inputs import resolve_platform_file
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context):
    config_file = resolve_platform_file(
        LaunchConfiguration("config_file").perform(context), "config_file")
    namespace = LaunchConfiguration("namespace").perform(context).strip()
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context)
    overrides = {"use_sim_time": use_sim_time != "false"}
    for name in ("ouster_topic", "hokuyo_topic", "output_topic", "target_frame"):
        value = LaunchConfiguration(name).perform(context).strip()
        if value:
            overrides[name] = value

    remappings = []
    if LaunchConfiguration("use_namespaced_tf").perform(context) == "true":
        remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]
    return [
        LogInfo(msg=(
            f"HSKY PointCloud fusion parameters from '{config_file}' "
            f"namespace={namespace!r} sim_time={overrides['use_sim_time']}")),
        Node(
            package="hsky_lidar_fusion",
            executable="lidar_fusion_node",
            name="lidar_fusion",
            namespace=namespace,
            output="screen",
            remappings=remappings,
            parameters=[str(config_file), overrides],
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    config_dir = Path(get_package_share_directory("hsky_lidar_fusion")) / "config"
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="sim", choices=["sim"]),
        DeclareLaunchArgument(
            "config_file",
            default_value=str(config_dir / "fusion.yaml"),
            description="Native ROS parameter YAML for the Fusion Node."),
        DeclareLaunchArgument("namespace", default_value="husky"),
        DeclareLaunchArgument("ouster_topic", default_value=""),
        DeclareLaunchArgument("hokuyo_topic", default_value=""),
        DeclareLaunchArgument("output_topic", default_value=""),
        DeclareLaunchArgument("target_frame", default_value=""),
        DeclareLaunchArgument(
            "use_sim_time", default_value="auto", choices=["auto", "true", "false"]),
        DeclareLaunchArgument(
            "use_namespaced_tf", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=_launch_setup),
    ])
