"""Ouster uses selected URDF geometry; Hokuyo uses the shared static envelope."""

import os
from pathlib import Path
import shlex

import yaml

from ament_index_python.packages import get_package_share_directory
from hsky_robot_envelope import load_envelope
from hsky_common.launch_inputs import resolve_platform_file
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_setup(context):
    sensor = LaunchConfiguration('sensor').perform(context)
    mode = LaunchConfiguration('mode').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    if use_sim_time == 'auto':
        use_sim_time = 'true'
    packaged_config = Path(get_package_share_directory('hsky_self_filtering_ros')) / 'config' / f'{sensor}_{mode}.yaml'
    config = resolve_platform_file(LaunchConfiguration('filter_config').perform(context) or str(packaged_config),
                           'filter_config')
    # Older custom files rely on launch for these two backend-specific values.
    # Seed only those defaults; all other omitted parameters keep their Node defaults.
    parameter_files = []
    if Path(config) != packaged_config.resolve():
        presets = yaml.safe_load(packaged_config.read_text())[f'/**/{sensor}_self_filter']['ros__parameters']
        keys = ('max_input_age_sec', 'point_type') if sensor == 'ouster' else ('max_input_age_sec',)
        parameter_files.append({key: presets[key] for key in keys})
    parameter_files.append(config)
    parameters = {'use_sim_time': use_sim_time == 'true'}
    max_age = LaunchConfiguration('max_input_age_sec').perform(context)
    if max_age != 'auto':
        parameters['max_input_age_sec'] = float(max_age)
    if sensor == 'ouster':
        point_type = LaunchConfiguration('point_type').perform(context)
        if point_type != 'auto':
            parameters['point_type'] = point_type
        model = LaunchConfiguration('robot_description').perform(context)
        if not model:
            description = resolve_platform_file(LaunchConfiguration('description_file').perform(context),
                                        'description_file')
            command = [FindExecutable(name='xacro'), ' ', shlex.quote(description),
                       ' use_control:=false use_manipulator_control:=false',
                       ' backend:=gazebo']
            for argument in ('namespace', 'use_imu', 'use_hokuyo', 'use_ouster',
                             'use_ouster_imu', 'use_wrist_camera', 'use_basket_camera', 'use_wheel_contacts',
                             'top_accessory', 'front_storage_box_divider',
                             'xarm_kinematics_file', 'xarm_dynamics_file'):
                value = LaunchConfiguration(argument).perform(context)
                if value:
                    if argument in ('xarm_kinematics_file', 'xarm_dynamics_file'):
                        value = resolve_platform_file(value, argument)
                    command.extend([' ', shlex.quote(f'{argument}:={value}')])
            model = Command(command)
        parameters['robot_description'] = ParameterValue(model, value_type=str)
    else:
        envelope_path = LaunchConfiguration('envelope_config_file').perform(context)
        envelope = load_envelope(resolve_platform_file(envelope_path or os.path.join(
            get_package_share_directory('hsky_robot_envelope'), 'config', 'robot_envelope.yaml'),
            'envelope_config_file'))
        bounds = envelope.bounds_3d('self_filter')
        parameters.update({
            'filter_frame': envelope.frame_id,
            'attached_boxes.names': ['vehicle_envelope'],
            'attached_boxes.vehicle_envelope.frame_id': envelope.frame_id,
            'attached_boxes.vehicle_envelope.min': [bounds.xmin, bounds.ymin, bounds.zmin],
            'attached_boxes.vehicle_envelope.max': [bounds.xmax, bounds.ymax, bounds.zmax],
        })
    remappings = [('/diagnostics', 'diagnostics')]
    if LaunchConfiguration('use_namespaced_tf').perform(context) == 'true':
        remappings += [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    return [Node(
        package='hsky_self_filtering_ros',
        executable='pointcloud_self_filter_node' if sensor == 'ouster' else 'laserscan_self_filter_node',
        name=f'{sensor}_self_filter', namespace=LaunchConfiguration('namespace'),
        output='screen', parameters=[*parameter_files, parameters], remappings=remappings,
        additional_env={'OMP_NUM_THREADS': LaunchConfiguration('self_filter_threads')},
    )]


def generate_launch_description():
    description = os.path.join(get_package_share_directory('hsky_description'), 'urdf', 'hsky_unified.urdf.xacro')
    arguments = [
        DeclareLaunchArgument('mode', default_value='sim', choices=['sim']),
        DeclareLaunchArgument('sensor', choices=['ouster', 'hokuyo']),
        DeclareLaunchArgument('namespace', default_value='husky'),
        DeclareLaunchArgument('filter_config', default_value=''),
        DeclareLaunchArgument('envelope_config_file', default_value='',
                              description='Shared Envelope for Hokuyo; Ouster uses URDF geometry only'),
        DeclareLaunchArgument('robot_description', default_value='',
                              description='Expanded platform URDF for Ouster. Empty uses description_file.'),
        DeclareLaunchArgument('description_file', default_value=description),
        DeclareLaunchArgument('use_sim_time', default_value='auto', choices=['auto', 'true', 'false']),
        DeclareLaunchArgument('use_namespaced_tf', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('max_input_age_sec', default_value='auto'),
        DeclareLaunchArgument('point_type', default_value='auto',
                              choices=['auto', 'xyz', 'xyzrgb', 'xyzir', 'ouster', 'hesai', 'robosense', 'pandar']),
        DeclareLaunchArgument('self_filter_threads', default_value='4'),
        DeclareLaunchArgument('top_accessory', default_value='none', choices=['none', 'basket', 'basket_lid'],
                              description='Select the front storage box and lid for the standalone Ouster model'),
        DeclareLaunchArgument('front_storage_box_divider', default_value='true', choices=['true', 'false'],
                              description='Fit the removable divider in the front storage box'),
        DeclareLaunchArgument('xarm_kinematics_file', default_value=''),
        DeclareLaunchArgument('xarm_dynamics_file', default_value=''),
    ]
    arguments += [DeclareLaunchArgument(name, default_value='true', choices=['true', 'false'])
                  for name in ('use_imu', 'use_hokuyo', 'use_ouster', 'use_ouster_imu', 'use_wrist_camera', 'use_basket_camera')]
    arguments.append(DeclareLaunchArgument('use_wheel_contacts', default_value='false', choices=['true', 'false']))
    return LaunchDescription(arguments + [OpaqueFunction(function=_launch_setup)])
