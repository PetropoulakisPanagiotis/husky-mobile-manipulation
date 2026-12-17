"""Compose sensor masks, downsampled Ouster fusion, and obstacle cleanup."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from hsky_robot_envelope import load_envelope
from hsky_common.launch_inputs import resolve_platform_file
from hsky_self_filtering_ros.topic_contract import (
    obstacle_config, ros_parameter_overrides, shared_topic,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.utilities import make_namespace_absolute, prefix_namespace


def _include(launch_file, arguments):
    source = PythonLaunchDescriptionSource(str(launch_file))
    return GroupAction(actions=[IncludeLaunchDescription(source, launch_arguments=arguments.items())])


def _launch_setup(context):
    values = context.launch_configurations.copy()
    mode = values['mode']
    if values['use_sim_time'] == 'auto':
        values['use_sim_time'] = 'true'
    # Resolve the same namespace for parameter selectors and child nodes.
    namespace = make_namespace_absolute(prefix_namespace(
        context.launch_configurations.get('ros_namespace'), values['namespace'])) or '/'
    share = Path(get_package_share_directory('hsky_self_filtering_ros'))
    common = {name: values[name] for name in ('use_sim_time', 'use_namespaced_tf')}
    common['namespace'] = namespace
    enabled = {sensor: values[f'use_{sensor}'] == 'true' and
               values[f'use_{sensor}_self_filter'] == 'true' for sensor in ('ouster', 'hokuyo')}
    # Local filters publish the Fusion feeds when enabled. Otherwise the feeds
    # come from the external sources named by the Fusion config.
    fusion_enabled = all(values[name] == 'true' for name in (
        'use_lidar_fusion', 'use_ouster', 'use_hokuyo'))
    publish_envelope = values['use_robot_envelope'] == 'true'
    if enabled['hokuyo'] or fusion_enabled or publish_envelope:
        envelope_file = resolve_platform_file(
            values['robot_envelope_config'] or
            'package://hsky_robot_envelope/config/robot_envelope.yaml', 'robot_envelope_config')
        envelope = load_envelope(envelope_file)

    local_fusion_inputs = {}
    actions = []
    for sensor in ('ouster', 'hokuyo'):
        if not enabled[sensor]:
            continue
        default_preset = share / 'config' / f'{sensor}_{mode}.yaml'
        selected_preset = Path(resolve_platform_file(
            values[f'{sensor}_self_filter_config'] or str(default_preset),
            f'{sensor}_self_filter_config'))
        node_name = f'{sensor}_self_filter'
        parameters = ros_parameter_overrides(selected_preset, node_name, namespace)
        arguments = {
            **common, 'mode': mode, 'sensor': sensor,
            'filter_config': str(selected_preset),
        }
        if fusion_enabled:
            output_parameter = 'output_topic' if sensor == 'ouster' else 'output_cloud_topic'
            if output_parameter not in parameters and selected_preset != default_preset.resolve():
                parameters = ros_parameter_overrides(default_preset, node_name, namespace)
            local_fusion_inputs[f'{sensor}_topic'] = shared_topic(
                parameters[output_parameter], f'{selected_preset}: {output_parameter}')
        if sensor == 'hokuyo':
            arguments['envelope_config_file'] = envelope_file
        elif values['robot_description']:
            arguments['robot_description'] = values['robot_description']
        else:
            for name in ('description_file', 'use_imu', 'use_hokuyo', 'use_ouster',
                         'use_ouster_imu', 'use_wrist_camera', 'use_basket_camera', 'use_wheel_contacts',
                         'top_accessory', 'front_storage_box_divider',
                         'xarm_kinematics_file', 'xarm_dynamics_file'):
                if values[name]:
                    arguments[name] = values[name]
        actions.append(_include(share / 'launch' / 'self_filter.launch.py', arguments))
    if fusion_enabled:
        fusion_share = Path(get_package_share_directory('hsky_lidar_fusion'))
        obstacle_share = Path(get_package_share_directory('hsky_obstacle_filtering'))
        fusion_default = fusion_share / 'config' / 'fusion.yaml'
        fusion_file = Path(resolve_platform_file(
            values['lidar_fusion_config'] or str(fusion_default), 'lidar_fusion_config'))
        # Fusion owns the merged topic. Bind the consumer to the same effective value.
        fusion_parameters = ros_parameter_overrides(fusion_file, 'lidar_fusion', namespace)
        if fusion_file != fusion_default.resolve():
            fusion_parameters = {
                **ros_parameter_overrides(fusion_default, 'lidar_fusion', namespace), **fusion_parameters}
        merged_topic = shared_topic(fusion_parameters['output_topic'], f'{fusion_file}: output_topic')
        fusion_frame = fusion_parameters['target_frame']
        if not isinstance(fusion_frame, str):
            raise RuntimeError(f"{fusion_file}: target_frame must be a string")
        fusion_frame = fusion_frame.lstrip('/')
        envelope_frame = envelope.frame_id
        if fusion_frame != envelope_frame:
            raise RuntimeError(
                f"{fusion_file}: Fusion target_frame={fusion_frame!r} must match "
                f"{envelope_file}: Robot Envelope frame_id={envelope_frame!r}")

        fusion_inputs = {
            name: local_fusion_inputs[name] if name in local_fusion_inputs else
            shared_topic(fusion_parameters[name], f'{fusion_file}: {name}')
            for name in ('ouster_topic', 'hokuyo_topic')
        }
        fusion_arguments = {
            **common, **fusion_inputs, 'mode': mode,
            'config_file': str(fusion_file), 'output_topic': merged_topic, 'target_frame': fusion_frame,
        }
        actions.append(_include(fusion_share / 'launch' / 'lidar_fusion.launch.py', fusion_arguments))
        obstacle_file, output_topic = obstacle_config(
            values['post_fusion_cleanup_config'], namespace, values['obstacle_cloud_topic'])
        obstacle_arguments = {
            'namespace': namespace, 'use_sim_time': values['use_sim_time'],
            'config_file': obstacle_file, 'robot_envelope_config': envelope_file,
            'input_topic': merged_topic,
            'output_topic': output_topic,
        }
        actions.append(_include(obstacle_share / 'launch' / 'pointcloud_obstacle_filter.launch.py', obstacle_arguments))
    elif values['use_lidar_fusion'] == 'true':
        actions.append(LogInfo(msg='LiDAR fusion/cleanup disabled: both lidar sources must be enabled.'))
    if publish_envelope:
        envelope_share = Path(get_package_share_directory('hsky_robot_envelope'))
        arguments = {
            'namespace': namespace, 'use_sim_time': values['use_sim_time'],
            'mode': mode,
            'config_file': envelope_file,
        }
        actions.append(_include(envelope_share / 'launch' / 'robot_envelope.launch.py', arguments))
    actions.append(LogInfo(msg=f"Sensor processing: fusion={fusion_enabled}"))
    return actions


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('mode', default_value='sim', choices=['sim']),
        DeclareLaunchArgument('namespace', default_value='husky'),
        DeclareLaunchArgument('use_sim_time', default_value='auto', choices=['auto', 'true', 'false']),
        DeclareLaunchArgument('robot_description', default_value='',
                              description='Expanded platform URDF for Ouster. Empty uses description_file.'),
        DeclareLaunchArgument('description_file', default_value='package://hsky_description/urdf/hsky_unified.urdf.xacro'),
        DeclareLaunchArgument('use_lidar_fusion', default_value='true', choices=['true', 'false']),
    ]
    arguments += [DeclareLaunchArgument(name, default_value='true', choices=['true', 'false'])
                  for name in ('use_namespaced_tf', 'use_ouster', 'use_hokuyo',
                               'use_ouster_self_filter', 'use_hokuyo_self_filter',
                               'use_robot_envelope', 'use_imu', 'use_ouster_imu', 'use_wrist_camera', 'use_basket_camera')]
    arguments.append(DeclareLaunchArgument('use_wheel_contacts', default_value='false', choices=['true', 'false']))
    arguments += [DeclareLaunchArgument(name, default_value='') for name in (
        'ouster_self_filter_config', 'hokuyo_self_filter_config', 'lidar_fusion_config',
        'robot_envelope_config', 'post_fusion_cleanup_config', 'obstacle_cloud_topic',
        'xarm_kinematics_file', 'xarm_dynamics_file',
    )]
    arguments += [
        DeclareLaunchArgument('top_accessory', default_value='none', choices=['none', 'basket', 'basket_lid'],
                              description='Select the front storage box and lid for the standalone Ouster model'),
        DeclareLaunchArgument('front_storage_box_divider', default_value='true', choices=['true', 'false'],
                              description='Fit the removable divider in the front storage box'),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=_launch_setup)])
