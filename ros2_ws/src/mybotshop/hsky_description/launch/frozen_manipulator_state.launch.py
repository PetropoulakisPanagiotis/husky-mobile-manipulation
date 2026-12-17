#!/usr/bin/env python3
"""TF-only joint states for a stationary simulated arm and gripper."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    arguments = [
        DeclareLaunchArgument(
            "namespace",
            default_value="/husky",
            description="Robot namespace.",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            choices=["true", "false"],
        ),
        DeclareLaunchArgument(
            "config_file",
            description="YAML containing the frozen arm/gripper pose.",
        ),
        DeclareLaunchArgument(
            "joint_states_topic",
            default_value="platform/joint_states",
            description="JointState topic consumed by robot_state_publisher.",
        ),
    ]

    namespace = LaunchConfiguration("namespace")
    use_sim_time = LaunchConfiguration("use_sim_time")
    config_file = LaunchConfiguration("config_file")
    joint_states_topic = LaunchConfiguration("joint_states_topic")

    node = Node(
        package="hsky_description",
        executable="frozen_manipulator_joint_state.py",
        name="frozen_manipulator_joint_state",
        namespace=namespace,
        output="screen",
        parameters=[
            config_file,
            {"use_sim_time": use_sim_time},
        ],
        remappings=[
            ("joint_states", joint_states_topic),
        ],
    )

    return LaunchDescription(arguments + [node])
