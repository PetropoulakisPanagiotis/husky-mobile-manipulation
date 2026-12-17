"""Select a pose-specific saved COM estimate by accessory and mass model."""

from hsky_common.launch_inputs import resolve_platform_file
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def _start(context):
    accessory = LaunchConfiguration('top_accessory').perform(context)
    mode = LaunchConfiguration('center_of_mass_mode').perform(context)
    profile = LaunchConfiguration('inertial_profile').perform(context)
    if mode == 'auto':
        mode = 'physical' if profile == 'physical' else 'nominal'
    config = LaunchConfiguration('center_of_mass_config').perform(context)
    if mode == 'both' and config != 'auto':
        raise RuntimeError('COM mode both requires center_of_mass_config:=auto.')
    modes = ('nominal', 'physical') if mode == 'both' else (mode,)
    nodes = []
    for selected in modes:
        source = config if config != 'auto' else (
            'package://hsky_description/config/mass_properties/'
            f'{accessory}/center_of_mass_{selected}.yaml')
        path = resolve_platform_file(source, 'center_of_mass_config')
        with open(path, encoding='utf-8') as stream:
            params = yaml.safe_load(stream)['/**']['ros__parameters']
        if params.get('top_accessory') != accessory:
            raise RuntimeError(f'COM config {path} does not match {accessory}; regenerate it.')
        kind = 'nominal_urdf' if selected == 'nominal' else 'unvalidated_physical_estimate'
        if params.get('inertial_profile') == 'mixed':
            raise RuntimeError(f'COM config {path} uses a legacy mixed inertial profile; regenerate it.')
        if params.get('estimate_kind') != kind:
            raise RuntimeError(f'COM config {path} does not match mode {selected}.')
        if (profile == 'physical' and selected == 'physical' and params.get('estimate_valid')
                and (params.get('inertial_profile'), params.get('mass_source')) != ('physical', 'urdf')):
            raise RuntimeError(f'COM config {path} is not from a physical-profile URDF; regenerate without --mass-model.')
        overrides = {'use_sim_time': ParameterValue(
            LaunchConfiguration('use_sim_time'), value_type=bool)}
        remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
        name = 'center_of_mass_visualizer'
        if mode == 'both':
            name += '_' + selected
            # Distinct point topics and TF children; marker namespaces differ by mode.
            remaps.append(('mass_properties/center_of_mass',
                           f'mass_properties/center_of_mass_{selected}'))
            overrides['com_frame'] = f'{selected}_center_of_mass'
        nodes.append(Node(
            package='hsky_description', executable='center_of_mass_viz.py',
            name=name, namespace=LaunchConfiguration('namespace'),
            parameters=[path, overrides], remappings=remaps, output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='/husky'),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('top_accessory', default_value='none', choices=['none', 'basket', 'basket_lid']),
        DeclareLaunchArgument('inertial_profile', default_value='lightweight',
                              choices=['lightweight', 'physical']),
        DeclareLaunchArgument('center_of_mass_mode', default_value='auto',
                              choices=['auto', 'nominal', 'physical', 'both']),
        DeclareLaunchArgument('center_of_mass_config', default_value='auto'),
        OpaqueFunction(function=_start),
    ])
