"""Verify Gazebo sensor switches against the model passed to RSP and the bridge actions."""

import importlib.util
import math
from pathlib import Path
from unittest.mock import patch
from xml.etree import ElementTree

import pytest
import yaml
from ament_index_python.packages import get_package_share_path
from launch import LaunchContext
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, SetLaunchConfiguration,
)
from launch.substitutions import Command
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node


PACKAGE = Path(__file__).resolve().parents[1]
CAMERAS = {
    name: {name + suffix for suffix in ('_gz_bridge', '_gz_image_bridge', '_gz_depth_bridge')}
    for name in ('wrist_camera', 'basket_camera')
}
DEVICES = {
    'imu': ({'imu'}, {'imu_gz_bridge'}),
    'hokuyo': ({'hokuyo_laser'}, {'hokuyo_gz_bridge'}),
    'ouster': ({'gpu_lidar'}, {'ouster_gz_bridge'}),
    'ouster_imu': ({'ouster_imu'}, {'ouster_imu_gz_bridge'}),
    'wrist_camera': ({'wrist_camera'}, CAMERAS['wrist_camera']),
    'basket_camera': ({'basket_camera'}, CAMERAS['basket_camera']),
    'wheel_contacts': (
        {side + '_contact_sensor' for side in ('front_left', 'front_right', 'rear_left', 'rear_right')},
        {'wheel_contacts_bridge'},
    ),
}


@pytest.mark.parametrize('switch,absent', [
    ('all_on', set()),
    *((name, {name}) for name in DEVICES if name != 'ouster'),
    ('ouster', {'ouster', 'ouster_imu'}),
    ('no_basket', {'basket_camera'}),
    ('no_divider', set()),
    ('manipulator', {'wrist_camera'}),
])
def test_sensor_and_bridges_follow_the_same_switch(switch, absent):
    spec = importlib.util.spec_from_file_location('fortress', PACKAGE / 'launch/fortress_united.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    context = LaunchContext()
    context.launch_configurations.update(
        top_accessory='basket', use_control='false', use_rviz='false', use_wheel_contacts='true')
    if switch == 'no_basket':
        context.launch_configurations['top_accessory'] = 'none'
    elif switch == 'no_divider':
        context.launch_configurations['front_storage_box_divider'] = 'false'
    elif switch != 'all_on':
        context.launch_configurations['use_' + switch] = 'false'

    nodes = {}

    def record_node(**kwargs):
        action = Node(**kwargs)
        nodes[action] = kwargs
        return action

    with patch.object(module, 'Node', side_effect=record_node):
        description = module.generate_launch_description()

    enabled = {}
    filter_args = {}

    def visit(actions):
        for action in actions:
            if action.condition and not action.condition.evaluate(context):
                continue
            if isinstance(action, (DeclareLaunchArgument, SetLaunchConfiguration, OpaqueFunction)):
                action.execute(context)
            elif isinstance(action, IncludeLaunchDescription):
                arguments = dict(action.launch_arguments)
                if 'ouster_self_filter_config' in arguments:
                    filter_args.update(arguments)
            elif isinstance(action, GroupAction):
                visit(action.get_sub_entities())
            elif action in nodes and isinstance(nodes[action].get('name'), str):
                enabled[nodes[action]['name']] = nodes[action]

    with patch.object(Command, 'perform', autospec=True, side_effect=Command.perform) as expand:
        visit(description.entities)
        rsp_parameters = enabled['robot_state_publisher']['parameters'][0]
        description = rsp_parameters['robot_description'].evaluate(context)
        filter_model = perform_substitutions(
            context, normalize_to_list_of_substitutions(filter_args['robot_description']))
        assert description == filter_model
        expand.assert_called_once()
    model = ElementTree.fromstring(description)
    sensors = {sensor.get('name') for sensor in model.findall('gazebo/sensor')}
    bridges = set(enabled)
    for name, (sensor_names, bridge_names) in DEVICES.items():
        assert sensors & sensor_names == (set() if name in absent else sensor_names)
        assert bridges & bridge_names == (set() if name in absent else bridge_names)
    assert (model.find("link[@name='basket_camera_sensor_link']") is not None) == (switch != 'no_basket')
    divider = model.find("link[@name='front_storage_box_link']/collision[@name='front_storage_box_divider_collision']")
    assert (divider is not None) == (switch not in ('no_basket', 'no_divider'))

    if switch == 'manipulator':
        assert model.find("link[@name='arm_link_base']") is None
        preset = perform_substitutions(context, normalize_to_list_of_substitutions(
            filter_args['ouster_self_filter_config']))
        assert preset.endswith('ouster_sim_base_only.yaml')
        path = get_package_share_path('hsky_self_filtering_ros') / 'config/ouster_sim_base_only.yaml'
        params = yaml.safe_load(path.read_text())['/**/ouster_self_filter']['ros__parameters']
        for name in params['model']['urdf']['include_links']:
            assert model.find(f"link[@name='{name}']/collision") is not None
        default = yaml.safe_load(path.with_name('ouster_sim.yaml').read_text())['/**/ouster_self_filter']['ros__parameters']
        for name in ('input_topic', 'output_topic', 'self_only_output_topic', 'downsampling'):
            assert params[name] == default[name]

    if switch == 'all_on':
        ray = model.find("gazebo/sensor[@name='gpu_lidar']/ray")
        path = get_package_share_path('hsky_self_filtering_ros') / 'config/ouster_sim.yaml'
        params = yaml.safe_load(path.read_text())['/**/ouster_self_filter']['ros__parameters']
        sampling = params['visual_surface']
        assert sampling['min_range_m'] == float(ray.findtext('range/min'))
        # Ogre2 selects a power-of-two texture for the densest 90-degree cube face.
        face_samples = []
        for axis in ray.findall('scan/*'):
            fov = float(axis.findtext('max_angle')) - float(axis.findtext('min_angle'))
            count = int(axis.findtext('samples')) * float(axis.findtext('resolution'))
            face_samples.append(int(0.5 * math.pi * count / fov))
        face_pixels = max(128, min(1024, 1 << (max(face_samples) - 1).bit_length()))
        assert sampling['cubemap_face_pixels'] == face_pixels
