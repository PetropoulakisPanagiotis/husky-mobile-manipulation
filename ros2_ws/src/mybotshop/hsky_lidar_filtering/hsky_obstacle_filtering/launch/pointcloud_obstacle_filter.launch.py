"""Launch obstacle filtering with the shared Robot Envelope."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from hsky_robot_envelope import load_envelope
from hsky_common.launch_inputs import resolve_platform_file
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context):
    values = {name: LaunchConfiguration(name).perform(context) for name in (
        'namespace', 'use_sim_time', 'config_file', 'robot_envelope_config', 'input_topic', 'output_topic',
    )}
    config_file = resolve_platform_file(values['config_file'], 'config_file')
    envelope_config = resolve_platform_file(
        values['robot_envelope_config'] or
        'package://hsky_robot_envelope/config/robot_envelope.yaml',
        'robot_envelope_config')
    envelope = load_envelope(envelope_config)
    bounds = envelope.bounds_3d()
    parameters = {
        'use_sim_time': values['use_sim_time'] == 'true',
        'filter_frame': envelope.frame_id,
        'envelope.min': [bounds.xmin, bounds.ymin, bounds.zmin],
        'envelope.max': [bounds.xmax, bounds.ymax, bounds.zmax],
    }
    for topic in ('input_topic', 'output_topic'):
        if values[topic]:
            parameters[topic] = values[topic]
    return [Node(
        package='hsky_obstacle_filtering', executable='pointcloud_obstacle_filter_node',
        name='pointcloud_obstacle_filter', namespace=values['namespace'], output='screen',
        parameters=[str(config_file), parameters],
        remappings=[('/diagnostics', 'diagnostics')],
    )]


def generate_launch_description():
    share = Path(get_package_share_directory('hsky_obstacle_filtering'))
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='husky'),
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('config_file', default_value=str(share / 'config' / 'pointcloud_obstacle_filter.yaml')),
        DeclareLaunchArgument('robot_envelope_config', default_value=''),
        DeclareLaunchArgument('input_topic', default_value=''),
        DeclareLaunchArgument('output_topic', default_value=''),
        OpaqueFunction(function=_launch_setup),
    ])
