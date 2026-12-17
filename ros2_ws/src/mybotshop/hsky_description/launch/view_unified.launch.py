#!/usr/bin/env python3

import shutil
import subprocess
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value: str) -> bool:
    return value.strip().lower() in {"1", "true", "yes", "on"}


def _build_nodes(context):
    package_share = Path(get_package_share_directory("hsky_description"))
    description_file = package_share / "urdf" / "hsky_unified.urdf.xacro"

    namespace = LaunchConfiguration("namespace").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context)
    use_sim_time_bool = _as_bool(use_sim_time)
    backend = LaunchConfiguration("backend").perform(context)
    use_control = LaunchConfiguration("use_control").perform(context)
    top_accessory = LaunchConfiguration("top_accessory").perform(context)
    front_storage_box_divider = LaunchConfiguration("front_storage_box_divider").perform(context)

    xarm_kinematics_file = LaunchConfiguration("xarm_kinematics_file").perform(context)
    xarm_dynamics_file = LaunchConfiguration("xarm_dynamics_file").perform(context)
    rviz_config = LaunchConfiguration("rviz_config")
    run_joint_state_gui = LaunchConfiguration("run_joint_state_gui")
    run_rviz = LaunchConfiguration("run_rviz")

    xacro_executable = shutil.which("xacro") or "xacro"
    xacro_command = [
        xacro_executable,
        str(description_file),
        f"namespace:={namespace}",
        f"backend:={backend}",
        f"use_control:={use_control}",
        f"top_accessory:={top_accessory}",
        f"front_storage_box_divider:={front_storage_box_divider}",
        f"xarm_kinematics_file:={xarm_kinematics_file}",
    ]
    if xarm_dynamics_file:
        xacro_command.append(f"xarm_dynamics_file:={xarm_dynamics_file}")
    robot_description_content = subprocess.check_output(xacro_command, text=True)

    fd, temp_path = tempfile.mkstemp(
        suffix=".urdf",
        prefix="hsky_unified_view_",
    )
    with open(fd, "w", encoding="utf-8") as f:
        f.write(robot_description_content)
    output_urdf = Path(temp_path)

    robot_description = {"robot_description": robot_description_content}

    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {"use_sim_time": use_sim_time_bool}],
    )

    joint_state_gui_node = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        output="screen",
        arguments=[str(output_urdf)],
        parameters=[{"use_sim_time": use_sim_time_bool}],
        condition=IfCondition(run_joint_state_gui),
    )

    joint_state_node = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        output="screen",
        arguments=[str(output_urdf)],
        parameters=[{"use_sim_time": use_sim_time_bool}],
        condition=UnlessCondition(run_joint_state_gui),
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": use_sim_time_bool}],
        condition=IfCondition(run_rviz),
    )

    return [rsp_node, joint_state_node, joint_state_gui_node, rviz_node]


def generate_launch_description():
    package_share = Path(get_package_share_directory("hsky_description"))
    default_xarm_kinematics = package_share / "urdf" / "config" / "xarm6" / "kinematics" / "default.yaml"
    default_rviz_config = package_share / "rviz" / "robot.rviz"

    return LaunchDescription(
        [
            DeclareLaunchArgument("namespace", default_value="husky"),
            DeclareLaunchArgument("xarm_kinematics_file", default_value=str(default_xarm_kinematics)),
            DeclareLaunchArgument("xarm_dynamics_file", default_value="",
                                  description="Override the dynamics file selected by the backend."),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("backend", default_value="gazebo", choices=["gazebo", "mujoco"]),
            DeclareLaunchArgument("use_control", default_value="false"),
            DeclareLaunchArgument(
                "top_accessory",
                default_value="none",
                choices=["none", "basket", "basket_lid"],
            ),
            DeclareLaunchArgument("front_storage_box_divider", default_value="true", choices=["true", "false"],
                                  description="Install the divider in the front storage box."),
            DeclareLaunchArgument("run_joint_state_gui", default_value="true"),
            DeclareLaunchArgument("run_rviz", default_value="true"),
            DeclareLaunchArgument("rviz_config", default_value=str(default_rviz_config)),
            OpaqueFunction(function=_build_nodes),
        ]
    )
