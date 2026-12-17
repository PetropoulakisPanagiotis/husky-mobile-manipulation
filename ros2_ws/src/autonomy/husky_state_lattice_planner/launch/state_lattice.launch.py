#!/usr/bin/env python3
"""Standalone ROS 2 Humble custom state lattice planner launch.

No Nav2, map server, GlobalPlanManager, controller or command publisher.
Compatible arguments with simple_astar.launch.py for navigation_demo switching.
"""
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from hsky_robot_envelope import load_envelope
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _boolean(text):
    value = str(text).strip().lower()
    if value in {'true', 'on', 'yes', '1'}:
        return True
    if value in {'false', 'off', 'no', '0'}:
        return False
    raise RuntimeError(f'Invalid boolean: {text}')


def setup(context):
    share = Path(get_package_share_directory('husky_state_lattice_planner'))
    path_str = LaunchConfiguration('params_file').perform(context).strip()
    params_file = Path(path_str).expanduser() if path_str else share / 'config' / 'state_lattice.yaml'
    with params_file.open(encoding='utf8') as stream:
        root = yaml.safe_load(stream)
    cfg = dict(root['husky_state_lattice_planner_node']['ros__parameters'])
    geometry_config = LaunchConfiguration('robot_envelope_config_file').perform(context).strip()
    envelope = load_envelope(geometry_config or None)
    rect = envelope.footprint_rectangle("planning")
    cfg.update(footprint_front=rect.front, footprint_rear=rect.rear,
               footprint_half_width=rect.half_width)
    if cfg.get('robot_frame', envelope.frame_id) != envelope.frame_id:
        raise RuntimeError('State Lattice robot_frame disagrees with envelope frame_id')
    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    if mode not in {'sim', 'real'}:
        raise RuntimeError('mode must be sim or real')
    namespace = LaunchConfiguration('namespace').perform(context).strip().strip('/') if _boolean(
        LaunchConfiguration('use_namespace').perform(context)) else ''
    tf_ns = _boolean(LaunchConfiguration('use_namespaced_tf').perform(context))
    st = LaunchConfiguration('use_sim_time').perform(context).lower().strip()
    cfg['use_sim_time'] = mode == 'sim' if st == 'auto' else _boolean(st)
    topic = LaunchConfiguration('grid_topic').perform(context).strip()
    service = LaunchConfiguration('planner_service').perform(context).strip()
    if topic:
        cfg['grid_topic'] = topic
    if service:
        cfg['planner_service'] = service
    if not cfg['grid_topic'] or not cfg['planner_service']:
        raise RuntimeError('grid_topic and planner_service must be nonempty')
    tf_remap = [('/tf','tf'),('/tf_static','tf_static')] if namespace and tf_ns else []
    print('[state_lattice] planning footprint:', rect)
    print('[state_lattice] independent C++ planner, namespace=', namespace,
          'grid=', cfg['grid_topic'], 'service=', cfg['planner_service'])
    return [Node(package='husky_state_lattice_planner',
                 executable='husky_state_lattice_planner_node',
                 name='husky_state_lattice_planner_node',
                 namespace=namespace,
                 parameters=[cfg],
                 remappings=tf_remap,
                 output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='sim'),
        DeclareLaunchArgument('params_file', default_value=''),
        DeclareLaunchArgument('robot_envelope_config_file', default_value=''),
        DeclareLaunchArgument('namespace', default_value='husky'),
        DeclareLaunchArgument('use_namespace', default_value='true'),
        DeclareLaunchArgument('use_namespaced_tf', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='auto'),
        DeclareLaunchArgument('grid_topic', default_value=''),
        DeclareLaunchArgument('planner_service', default_value=''),
        OpaqueFunction(function=setup),
    ])
