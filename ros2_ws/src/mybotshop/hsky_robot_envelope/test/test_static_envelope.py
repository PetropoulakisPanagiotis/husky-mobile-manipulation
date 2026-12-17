"""Source-only checks: python3 -m unittest discover -s test -p 'test_static_envelope.py'."""
import copy
import importlib.util
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import yaml

from hsky_robot_envelope import load_envelope


CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'robot_envelope.yaml'


class StaticRobotEnvelopeTests(unittest.TestCase):
    def setUp(self):
        self.envelope = load_envelope(CONFIG)

    def test_exact_current_geometry(self):
        self.assertEqual(self.envelope.frame_id, 'base_footprint')
        self.assertEqual(self.envelope.bounds_3d().as_dict(), {
            'xmin': -0.610, 'xmax': 0.500,
            'ymin': -0.335, 'ymax': 0.335,
            'zmin': 0.0, 'zmax': 1.310,
        })
        f = self.envelope.filter_parameters('self_filter')
        for k, v in {'min_x': -0.710, 'max_x': 0.600,
                     'min_y': -0.460, 'max_y': 0.460,
                     'min_z': 0.0, 'max_z': 1.310 + self.envelope.margins['self_filter']['z']}.items():
            self.assertAlmostEqual(f[k], v)
        b = self.envelope.bounds_2d('planning')
        for k, v in {'xmin': -0.660, 'xmax': 0.550,
                     'ymin': -0.405, 'ymax': 0.405}.items():
            self.assertAlmostEqual(b[k], v)

    def test_self_filter_z_offset_moves_only_the_top_face(self):
        data = yaml.safe_load(CONFIG.read_text())
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'envelope.yaml'
            for margin, expected_top in ((-0.90, 0.410), (-0.908395, 0.401605),
                                         (0.0, 1.310), (0.12, 1.430)):
                with self.subTest(margin=margin):
                    data['robot_envelope']['margins']['self_filter']['z'] = margin
                    path.write_text(yaml.safe_dump(data))
                    envelope = load_envelope(path)
                    box = envelope.bounds_3d('self_filter')
                    self.assertAlmostEqual(box.zmax, expected_top)
                    self.assertEqual(box.zmin, self.envelope.physical.zmin)
                    self.assertEqual(envelope.bounds_2d('self_filter'),
                                     self.envelope.bounds_2d('self_filter'))
                    self.assertEqual(envelope.physical, self.envelope.physical)
                    self.assertEqual(envelope.footprint_2d('planning'),
                                     self.envelope.footprint_2d('planning'))

    def test_planner_and_collision_polygon_match(self):
        rect = self.envelope.footprint_rectangle('planning')
        self.assertAlmostEqual(rect.front, 0.550)
        self.assertAlmostEqual(rect.rear, 0.660)
        self.assertAlmostEqual(rect.half_width, 0.405)
        polygon = self.envelope.footprint_2d('planning')
        self.assertEqual(len(polygon), 4)
        flat = [coordinate for x, y in polygon for coordinate in (x, y)]
        self.assertEqual(set(zip(flat[::2], flat[1::2])),
                         set(zip(self.envelope.stop_zone_points()[::2],
                                 self.envelope.stop_zone_points()[1::2])))

    def test_envelope_rejects_invalid_margin_and_bounds(self):
        initial = yaml.safe_load(CONFIG.read_text())
        for edit in [
            lambda d: d['robot_envelope']['margins']['planning'].update(x=-0.01),
            lambda d: d['robot_envelope']['margins']['planning'].update(y=-0.01),
            lambda d: d['robot_envelope']['margins']['self_filter'].update(x=-0.01),
            lambda d: d['robot_envelope']['margins']['self_filter'].update(y=-0.01),
            lambda d: d['robot_envelope']['margins']['self_filter'].update(z=float('inf')),
            lambda d: d['robot_envelope']['margins']['self_filter'].update(z=float('nan')),
            lambda d: d['robot_envelope']['margins']['self_filter'].update(z=-1.31),
            lambda d: d['robot_envelope']['margins']['self_filter'].update(z=-1.32),
            lambda d: d['robot_envelope']['bounds'].update(xmin=2),
            lambda d: d['robot_envelope']['bounds'].update(ymin=-0.3, ymax=0.4),
            lambda d: d['robot_envelope']['margins'].pop('planning'),
        ]:
            source = copy.deepcopy(initial)
            edit(source)
            with tempfile.TemporaryDirectory() as folder:
                temp = Path(folder) / 'envelope.yaml'
                temp.write_text(yaml.safe_dump(source))
                with self.assertRaises(ValueError):
                    load_envelope(temp)

    def test_zero_margin_is_physical(self):
        self.assertEqual(self.envelope.bounds_3d(),
                         self.envelope.bounds_3d(None))

    def test_publisher_launch_loads_geometry_and_footprint_topic_once(self):
        from launch import LaunchContext
        from launch_ros.actions import Node

        filename = CONFIG.parents[1] / 'launch' / 'robot_envelope.launch.py'
        spec = importlib.util.spec_from_file_location('robot_envelope_launch', filename)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        data = yaml.safe_load(CONFIG.read_text())
        visualization = data['robot_envelope']['visualization']
        visualization['planning_footprint_topic'] = '/fixture/custom_footprint'
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'envelope.yaml'
            path.write_text(yaml.safe_dump(data))
            context = LaunchContext()
            context.launch_configurations.update(
                namespace='fixture', config_file=str(path), mode='sim', use_sim_time='false')
            with patch.object(Path, 'open', autospec=True, side_effect=Path.open) as opened:
                actions = module._launch_setup(context)
            self.assertEqual(sum(call.args[0] == path for call in opened.call_args_list), 1)
            publisher = next(action for action in actions if isinstance(action, Node))
            parameters = publisher._Node__parameters[0]
            from launch_ros.utilities import evaluate_parameters

            effective, = evaluate_parameters(context, [parameters])
            self.assertFalse(effective['use_sim_time'])
            envelope = load_envelope(path)
            self.assertEqual(effective['margin_zmax'], envelope.bounds_3d('self_filter').zmax)
            self.assertEqual(effective['nominal_zmax'], envelope.physical.zmax)
            self.assertEqual(effective['planning_footprint_topic'], envelope.planning_footprint_topic)
            self.assertEqual(effective['planning_footprint_topic'], '/fixture/custom_footprint')

    def test_default_footprint_topic_without_visualization_section(self):
        data = yaml.safe_load(CONFIG.read_text())
        data['robot_envelope'].pop('visualization')
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'envelope.yaml'
            path.write_text(yaml.safe_dump(data))
            self.assertEqual(load_envelope(path).planning_footprint_topic, 'robot_envelope/footprint_planning')

    def test_publisher_rejects_changes_to_cached_geometry(self):
        import rclpy
        from rclpy.parameter import Parameter
        from rclpy.signals import SignalHandlerOptions

        filename = CONFIG.parents[1] / 'scripts' / 'static_robot_envelope.py'
        spec = importlib.util.spec_from_file_location('static_robot_envelope', filename)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        nominal = self.envelope.bounds_3d().as_dict()
        padded = self.envelope.bounds_3d('self_filter').as_dict()
        padded['zmax'] = 0.41
        planning = self.envelope.bounds_2d('planning')
        parameters = {
            f'{label}_{axis}': number
            for label, bounds in (('nominal', nominal), ('margin', padded), ('planning', planning))
            for axis, number in bounds.items()
        }
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'parameters.yaml'
            path.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
            rclpy.init(args=['--ros-args', '--params-file', str(path)],
                       signal_handler_options=SignalHandlerOptions.NO)
            try:
                node = module.StaticRobotEnvelope()
                try:
                    self.assertEqual(node.get_parameter('margin_zmax').value, padded['zmax'])
                    result, = node.set_parameters([Parameter('planning_xmax', value=0.9)])
                    self.assertFalse(result.successful)
                    self.assertEqual(node.get_parameter('planning_xmax').value, planning['xmax'])
                    self.assertEqual(len(node._planning_bounds), 6)
                    self.assertEqual(node._planning_bounds[1], planning['xmax'])
                finally:
                    node.destroy_node()
            finally:
                rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
