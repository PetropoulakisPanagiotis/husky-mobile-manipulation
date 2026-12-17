"""Exercise launch composition without spawning ROS processes."""

import importlib.util
import os
from pathlib import Path
import tempfile
import unittest

import yaml
from unittest.mock import patch

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.substitutions import Command
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.utilities import evaluate_parameters


PACKAGE = Path(__file__).resolve().parents[1]
STACK = PACKAGE.parent
MYBOTSHOP = STACK.parent


def package_share(package):
    location = STACK / package if (STACK / package).is_dir() else MYBOTSHOP / package
    return str(location)


def load_launch(filename):
    spec = importlib.util.spec_from_file_location(filename.replace('.', '_'), PACKAGE / 'launch' / filename)
    module = importlib.util.module_from_spec(spec)
    with patch('ament_index_python.packages.get_package_share_directory', side_effect=package_share):
        spec.loader.exec_module(module)
    return module


def context_for(module, **overrides):
    context = LaunchContext()
    with patch.object(module, 'get_package_share_directory', side_effect=package_share):
        description = module.generate_launch_description()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            if action.name in overrides:
                context.launch_configurations[action.name] = str(overrides[action.name])
            if action.name in overrides or action.default_value is not None:
                action.execute(context)
    return context


def includes(actions):
    result = []
    for action in actions:
        if isinstance(action, GroupAction):
            result.extend(includes(action.get_sub_entities()))
        elif isinstance(action, IncludeLaunchDescription):
            result.append({name: value for name, value in action.launch_arguments})
    return result


def parameters(node, context):
    values = {}
    for entry in node._Node__parameters:
        if isinstance(entry, dict):
            for key, value in entry.items():
                if isinstance(value, ParameterValue):
                    values[perform_substitutions(context, key)] = value
                else:
                    values.update(evaluate_parameters(context, [{key: value}])[0])
    return values


class LidarFilteringLaunchContractTest(unittest.TestCase):
    def setUp(self):
        self.module = load_launch('lidar_filtering.launch.py')

    def compose(self, **overrides):
        context = context_for(self.module, **overrides)
        with patch.object(self.module, 'get_package_share_directory', side_effect=package_share), \
             patch('ament_index_python.packages.get_package_share_directory', side_effect=package_share):
            return context, self.module._launch_setup(context)

    def test_fusion_uses_downsampled_ouster_and_forwards_clock(self):
        for clock, expected in [('auto', 'true'), ('true', 'true'), ('false', 'false')]:
            _, actions = self.compose(mode='sim', use_sim_time=clock)
            configs = includes(actions)
            fusion = next(item for item in configs if 'ouster_topic' in item)
            sensors = [item for item in configs if 'sensor' in item]
            self.assertEqual(len(sensors), 2)
            for child in configs:
                self.assertEqual(child['use_sim_time'], expected)
            self.assertEqual(sum('robot_envelope_config' in item for item in configs), 1)
            self.assertTrue(fusion['config_file'].endswith('/config/fusion.yaml'))
            obstacle = next(item for item in configs if 'robot_envelope_config' in item)
            self.assertTrue(obstacle['config_file'].endswith('/config/pointcloud_obstacle_filter.yaml'))
            self.assertEqual(fusion['ouster_topic'], 'sensors/lidar/ouster/points_downsampled')

    def test_fusion_disabled_has_no_fusion_or_cleanup(self):
        _, actions = self.compose(use_lidar_fusion='false')
        self.assertFalse(any('ouster_topic' in item for item in includes(actions)))
        self.assertFalse(any('robot_envelope_config' in item for item in includes(actions)))

    def test_unsupported_mode_is_rejected(self):
        with self.assertRaises(RuntimeError):
            self.compose(mode='invalid')

    def test_parent_config_does_not_leak_to_child_packages(self):
        context = context_for(self.module)
        context.launch_configurations['config_file'] = '/parent/navigation.yaml'
        with patch.object(self.module, 'get_package_share_directory', side_effect=package_share), \
             patch('ament_index_python.packages.get_package_share_directory', side_effect=package_share):
            configs = includes(self.module._launch_setup(context))
        child_configs = [item['config_file'] for item in configs if 'config_file' in item]
        self.assertEqual(len(child_configs), 3)
        self.assertFalse(any(path == '/parent/navigation.yaml' for path in child_configs))
        self.assertTrue(context.launch_configurations['description_file'])

    def test_external_filtered_sources_do_not_require_local_filters(self):
        _, actions = self.compose(use_ouster_self_filter='false', use_hokuyo_self_filter='false')
        configs = includes(actions)
        self.assertFalse(any('sensor' in item for item in configs))
        self.assertEqual(sum('ouster_topic' in item for item in configs), 1)
        self.assertEqual(sum('robot_envelope_config' in item for item in configs), 1)

    def test_fusion_resolves_local_and_external_inputs_per_sensor(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            ouster = folder / 'ouster with spaces.yaml'
            ouster.write_text(yaml.safe_dump({
                '/fixture/robot/ouster_self_filter': {'ros__parameters': {'output_topic': 'other/down'}},
                '/**/ouster_self_filter': {'ros__parameters': {'output_topic': '/custom/down'}},
            }, sort_keys=False))
            hokuyo = folder / 'hokuyo.yaml'
            hokuyo.write_text('/fixture:\n  "*/hokuyo_self_filter":\n    ros__parameters:\n'
                              '      output_cloud_topic: custom/scan_cloud\n')
            fusion = folder / 'fusion.yaml'
            fusion.write_text('/**/lidar_fusion:\n  ros__parameters:\n'
                              '    ouster_topic: external/ouster\n    hokuyo_topic: /external/hokuyo\n')
            for local_ouster, local_hokuyo in ((True, True), (False, True), (True, False), (False, False)):
                with self.subTest(local_ouster=local_ouster, local_hokuyo=local_hokuyo):
                    _, actions = self.compose(
                        namespace='/fixture/robot', lidar_fusion_config=str(fusion),
                        ouster_self_filter_config=str(ouster), hokuyo_self_filter_config=str(hokuyo),
                        use_ouster_self_filter=str(local_ouster).lower(),
                        use_hokuyo_self_filter=str(local_hokuyo).lower())
                    settings = next(item for item in includes(actions) if 'ouster_topic' in item)
                    self.assertEqual(settings['ouster_topic'], '/custom/down' if local_ouster else 'external/ouster')
                    self.assertEqual(settings['hokuyo_topic'], 'custom/scan_cloud' if local_hokuyo else '/external/hokuyo')

    def test_shared_topics_reject_node_private_names_before_creating_children(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / 'private.yaml'
            for node, argument, key in (
                    ('ouster_self_filter', 'ouster_self_filter_config', 'output_topic'),
                    ('hokuyo_self_filter', 'hokuyo_self_filter_config', 'output_cloud_topic'),
                    ('lidar_fusion', 'lidar_fusion_config', 'output_topic')):
                with self.subTest(node=node):
                    config.write_text(yaml.safe_dump({f'/**/{node}': {'ros__parameters': {key: '~/topic'}}}))
                    with self.assertRaisesRegex(RuntimeError, f'private.yaml: {key}.*shared ROS topic name'):
                        self.compose(**{argument: str(config)})

    def test_ros_parameter_selectors_merge_flat_and_nested_parameter_names(self):
        from hsky_self_filtering_ros.topic_contract import ros_parameter_overrides

        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / 'footprint.yaml'
            config.write_text(yaml.safe_dump({
                '/**': {'ros__parameters': {'FootprintApproach.footprint_topic': 'fallback', 'enabled': True}},
                '/fixture/robot/collision_monitor': {'ros__parameters': {
                    'FootprintApproach': {'footprint_topic': 'geometry/footprint'}}},
                '/other/collision_monitor': {'ros__parameters': {'FootprintApproach.footprint_topic': 'ignored'}},
            }, sort_keys=False))
            self.assertEqual(ros_parameter_overrides(config, 'collision_monitor', '/fixture/robot'), {
                'enabled': True, 'FootprintApproach.footprint_topic': 'geometry/footprint'})

    def test_disabled_sensor_disables_fusion_and_cleanup(self):
        _, actions = self.compose(use_hokuyo='false')
        self.assertFalse(any('ouster_topic' in item for item in includes(actions)))
        self.assertFalse(any('robot_envelope_config' in item for item in includes(actions)))

    def test_obstacle_filter_is_owned_by_its_package_and_override_is_forwarded(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'obstacle.yaml'
            path.write_text('/**/pointcloud_obstacle_filter:\n  ros__parameters:\n    output_topic: custom/out\n')
            context, actions = self.compose(post_fusion_cleanup_config=str(path))
            children = [entity for action in actions if isinstance(action, GroupAction)
                        for entity in action.get_sub_entities() if isinstance(entity, IncludeLaunchDescription)]
            obstacle = next(child for child in children
                            if 'robot_envelope_config' in dict(child.launch_arguments))
            self.assertEqual(dict(obstacle.launch_arguments)['config_file'], str(path))
            self.assertEqual(dict(obstacle.launch_arguments)['output_topic'], 'custom/out')
            with patch('ament_index_python.packages.get_package_share_directory', side_effect=package_share):
                obstacle.launch_description_source.get_launch_description(context)
            self.assertIn('hsky_obstacle_filtering', obstacle.launch_description_source.location)
            _, actions = self.compose(post_fusion_cleanup_config=str(path),
                                      obstacle_cloud_topic='/shared/obstacles')
            override = next(item for item in includes(actions) if 'robot_envelope_config' in item)
            self.assertEqual(override['output_topic'], '/shared/obstacles')

    def test_custom_fusion_topic_binds_obstacle_and_resolves_ros_node_selector(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'fusion with spaces.yaml'
            path.write_text(yaml.safe_dump({
                '/**/lidar_fusion': {'ros__parameters': {'output_topic': 'fallback/merged'}},
                '/fixture/robot/lidar_fusion': {'ros__parameters': {'output_topic': 'fixture/merged'}},
                '/unrelated/lidar_fusion': {'ros__parameters': {'target_frame': 'unrelated'}},
            }))
            _, actions = self.compose(namespace='/fixture/robot', lidar_fusion_config=str(path))
        configs = includes(actions)
        fusion = next(item for item in configs if 'ouster_topic' in item)
        obstacle = next(item for item in configs if 'robot_envelope_config' in item)
        self.assertEqual(fusion['output_topic'], 'fixture/merged')
        self.assertEqual(obstacle['input_topic'], fusion['output_topic'])
        self.assertEqual(fusion['target_frame'], 'base_footprint')

    def test_fusion_frame_must_match_shared_envelope(self):
        with tempfile.TemporaryDirectory() as directory:
            fusion = Path(directory) / 'wrong_frame.yaml'
            fusion.write_text('/**/lidar_fusion:\n  ros__parameters:\n    target_frame: base_link\n')
            with self.assertRaisesRegex(RuntimeError, "wrong_frame.yaml.*base_link.*robot_envelope.yaml.*base_footprint"):
                self.compose(lidar_fusion_config=str(fusion))

    def test_shared_envelope_path_is_forwarded_only_to_hokuyo(self):
        selected = MYBOTSHOP / 'hsky_robot_envelope/config/robot_envelope.yaml'
        _, actions = self.compose(robot_envelope_config=str(selected),
                                  use_robot_envelope='false', use_lidar_fusion='false')
        sensors = {item['sensor']: item for item in includes(actions) if 'sensor' in item}
        self.assertNotIn('envelope_config_file', sensors['ouster'])
        self.assertEqual(sensors['hokuyo']['envelope_config_file'], str(selected))

    def test_active_filter_config_is_prepared_even_without_fusion(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'malformed.yaml'
            path.write_text('- unexpected_sequence\n')
            with self.assertRaisesRegex(RuntimeError, 'malformed.yaml.*ROS parameter YAML'):
                self.compose(use_lidar_fusion='false', ouster_self_filter_config=str(path))

    def test_unused_files_do_not_block_ouster_only_or_external_sources(self):
        _, actions = self.compose(
            use_hokuyo_self_filter='false', use_lidar_fusion='false',
            use_robot_envelope='false', robot_envelope_config='package://missing/envelope.yaml',
            hokuyo_self_filter_config='/missing/hokuyo.yaml',
            lidar_fusion_config='/missing/fusion.yaml', post_fusion_cleanup_config='/missing/obstacle.yaml')
        self.assertEqual([item['sensor'] for item in includes(actions) if 'sensor' in item], ['ouster'])
        _, actions = self.compose(use_ouster_self_filter='false', use_hokuyo_self_filter='false',
                                  use_robot_envelope='false')
        self.assertEqual(sum('ouster_topic' in item for item in includes(actions)), 1)

    def test_enabled_envelope_publisher_rejects_missing_file(self):
        with self.assertRaisesRegex(RuntimeError, 'robot_envelope_config'):
            self.compose(robot_envelope_config='/missing/robot_envelope.yaml')

    def test_only_standalone_ouster_receives_top_accessory(self):
        for box in ('none', 'basket', 'basket_lid'):
            with self.subTest(top_accessory=box):
                _, actions = self.compose(top_accessory=box, front_storage_box_divider='false')
                sensors = {item['sensor']: item for item in includes(actions) if 'sensor' in item}
                self.assertEqual(sensors['ouster']['top_accessory'], box)
                self.assertEqual(sensors['ouster']['front_storage_box_divider'], 'false')
                self.assertNotIn('top_accessory', sensors['hokuyo'])
                self.assertNotIn('front_storage_box_divider', sensors['hokuyo'])

    def test_platform_xml_reaches_ouster_without_reading_model_files(self):
        xml = '<?xml version="1.0"?>\n<robot name="example"><!-- YAML: &amp; --></robot>\n'
        _, actions = self.compose(robot_description=xml)
        sensors = {item['sensor']: item for item in includes(actions) if 'sensor' in item}
        self.assertEqual(sensors['ouster']['robot_description'], xml)
        self.assertNotIn('description_file', sensors['ouster'])
        self.assertNotIn('robot_description', sensors['hokuyo'])

        single = load_launch('self_filter.launch.py')
        context = context_for(single, **sensors['ouster'], description_file='/missing/robot.xacro')
        with patch.object(single, 'get_package_share_directory', side_effect=package_share), \
             patch.object(Command, 'perform', side_effect=AssertionError('unexpected Xacro invocation')):
            node, = single._launch_setup(context)
            self.assertEqual(parameters(node, context)['robot_description'].evaluate(context), xml)


class FilterLaunchContractTest(unittest.TestCase):
    def test_ouster_uses_urdf_only_without_loading_vehicle_envelope(self):
        module = load_launch('self_filter.launch.py')
        context = context_for(module, sensor='ouster', mode='sim',
                              top_accessory='basket_lid', front_storage_box_divider='false',
                              envelope_config_file='/unused/envelope.yaml')
        with patch.object(module, 'get_package_share_directory', side_effect=package_share), \
             patch.object(module, 'load_envelope', side_effect=AssertionError(
                 'Ouster must not read the vehicle Envelope')):
            node, = module._launch_setup(context)
        values = parameters(node, context)
        self.assertFalse(any(key.startswith('attached_boxes.') for key in values))
        self.assertNotIn('filter_frame', values)  # Read from the Ouster config/default.
        config = node._Node__parameters[0].evaluate(context)
        self.assertEqual(config, PACKAGE / 'config' / 'ouster_sim.yaml')
        preset = yaml.safe_load(config.read_text())['/**/ouster_self_filter']['ros__parameters']
        self.assertEqual(preset['point_type'], 'xyz')
        self.assertEqual(preset['max_input_age_sec'], 0.5)
        self.assertNotIn('point_type', values)
        self.assertNotIn('max_input_age_sec', values)
        self.assertFalse(any(key.startswith('cleanup.') for key in values))
        value = values['robot_description']
        self.assertIsInstance(value, ParameterValue)
        self.assertIsInstance(value.value[0], Command)
        command = value.value[0].command
        text = ''.join(str(getattr(part, 'text', part)) for part in command)
        self.assertIn('backend:=gazebo', text)
        self.assertIn('top_accessory:=', text)
        self.assertIn('basket_lid', text)
        self.assertIn('front_storage_box_divider:=false', text)
        self.assertNotIn('use_simulation:=', text)

    def test_partial_custom_file_keeps_backend_defaults_and_allows_explicit_overrides(self):
        module = load_launch('self_filter.launch.py')
        with tempfile.TemporaryDirectory() as directory:
            custom = Path(directory) / 'ouster.yaml'
            custom.write_text('/**/ouster_self_filter:\n  ros__parameters:\n    point_type: xyzir\n')
            context = context_for(module, sensor='ouster', mode='sim', filter_config=str(custom),
                                  max_input_age_sec='1.75', point_type='xyz')
            with patch.object(module, 'get_package_share_directory', side_effect=package_share), \
                    patch.object(module, 'Node', side_effect=lambda **kwargs: kwargs):
                node, = module._launch_setup(context)
            defaults, file, overrides = node['parameters']
            self.assertEqual(defaults, {'max_input_age_sec': 0.5, 'point_type': 'xyz'})
            self.assertEqual(file, str(custom))
            self.assertEqual(overrides['point_type'], 'xyz')
            self.assertEqual(overrides['max_input_age_sec'], 1.75)

    def test_hokuyo_launch_injects_low_box(self):
        module = load_launch('self_filter.launch.py')
        context = context_for(module, sensor='hokuyo', mode='sim')
        with patch.object(module, 'get_package_share_directory', side_effect=package_share), \
             patch('ament_index_python.packages.get_package_share_directory', side_effect=package_share):
            node, = module._launch_setup(context)
            envelope = module.load_envelope()
        values = parameters(node, context)
        config = node._Node__parameters[0].evaluate(context)
        self.assertEqual(config, PACKAGE / 'config' / 'hokuyo_sim.yaml')
        preset = yaml.safe_load(config.read_text())['/**/hokuyo_self_filter']['ros__parameters']
        self.assertEqual(preset['max_input_age_sec'], 0.5)
        bounds = envelope.bounds_3d('self_filter')
        self.assertSequenceEqual(values['attached_boxes.names'], ['vehicle_envelope'])
        self.assertEqual(values['filter_frame'], envelope.frame_id)
        self.assertEqual(values['attached_boxes.vehicle_envelope.frame_id'], envelope.frame_id)
        self.assertSequenceEqual(values['attached_boxes.vehicle_envelope.min'],
                         [bounds.xmin, bounds.ymin, bounds.zmin])
        self.assertSequenceEqual(values['attached_boxes.vehicle_envelope.max'],
                         [bounds.xmax, bounds.ymax, bounds.zmax])
        self.assertNotIn('robot_description', values)
        self.assertFalse(any(key.startswith('cleanup.') for key in values))

    def test_removed_plate_choice_is_rejected(self):
        module = load_launch('self_filter.launch.py')
        with self.assertRaises(RuntimeError):
            context_for(module, sensor='ouster', top_accessory='plate')

    def test_xacro_file_arguments_with_spaces_are_executed_as_single_arguments(self):
        module = load_launch('self_filter.launch.py')
        with tempfile.TemporaryDirectory(prefix='hsky xacro paths ') as directory:
            description = Path(directory) / 'robot model.xacro'
            kinematics = Path(directory) / 'arm kinematics.yaml'
            kinematics.write_text('{}\n')
            description.write_text(
                '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="path_probe">'
                '<xacro:arg name="xarm_kinematics_file" default=""/>'
                '<link name="base_footprint"><visual name="$(arg xarm_kinematics_file)"/></link>'
                '</robot>')
            context = context_for(module, sensor='ouster', description_file=str(description),
                                  xarm_kinematics_file=str(kinematics))
            with patch.object(module, 'get_package_share_directory', side_effect=package_share):
                node, = module._launch_setup(context)
            command = parameters(node, context)['robot_description'].value[0]
            expanded = command.perform(context)
            self.assertIn('name="path_probe"', expanded)
            self.assertIn(str(kinematics), expanded)


class LaunchFilePathTest(unittest.TestCase):
    def test_file_forms_resolve_to_the_same_existing_file(self):
        for filename in ('self_filter.launch.py', 'lidar_filtering.launch.py'):
            module = load_launch(filename)
            # A real temporary home-relative file avoids changing the HOME environment.
            with self.subTest(launch=filename), tempfile.TemporaryDirectory(
                    prefix='.hsky path test ', dir=Path.home()) as directory:
                config = Path(directory) / 'filter config.yaml'
                config.write_text('{}\n')
                forms = [str(config), os.path.relpath(config),
                         '~/' + str(config.relative_to(Path.home())),
                         'package://fixture/filter config.yaml']
                with patch('ament_index_python.packages.get_package_share_directory', return_value=directory):
                    for value in forms:
                        with self.subTest(value=value):
                            self.assertEqual(module.resolve_platform_file(value, 'config_file'), str(config.resolve()))

    def test_bad_paths_report_argument_and_do_not_become_defaults(self):
        for filename in ('self_filter.launch.py', 'lidar_filtering.launch.py'):
            module = load_launch(filename)
            for value in ('/missing/filter.yaml', str(PACKAGE), 'package://fixture',
                          'package:///filter.yaml', 'package://fixture/', 'package://fixture//filter.yaml'):
                with self.subTest(launch=filename, value=value), self.assertRaisesRegex(RuntimeError, 'config_file'):
                    module.resolve_platform_file(value, 'config_file')

    def test_public_consumers_check_files_before_creating_nodes(self):
        for filename, overrides, argument in [
                ('self_filter.launch.py', {'sensor': 'ouster', 'filter_config': '/missing/filter.yaml'}, 'filter_config'),
                ('self_filter.launch.py', {'sensor': 'ouster', 'description_file': '/missing/robot.xacro'}, 'description_file'),
                ('self_filter.launch.py', {'sensor': 'hokuyo', 'envelope_config_file': '/missing/envelope.yaml'}, 'envelope_config_file'),
        ]:
            module = load_launch(filename)
            context = context_for(module, **overrides)
            with self.subTest(launch=filename, argument=argument), \
                    patch.object(module, 'get_package_share_directory', side_effect=package_share), \
                    patch.object(module, 'Node') as node:
                with self.assertRaisesRegex(RuntimeError, argument):
                    module._launch_setup(context)
                node.assert_not_called()

if __name__ == '__main__':
    unittest.main()
