"""Static regression checks for the shared controller ROS interface.

These do not claim runtime ROS graph or hardware validation.
"""
from pathlib import Path
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
PREFIX = 'navigation_controller/'



class ControllerInterfaceTests(unittest.TestCase):
    def test_all_controller_config_backends_share_api(self):
        for name in ('adaptive_pure_pursuit.yaml', 'adaptive_pure_pursuit_safe.yaml',
                     'nonlinear_pose_tracker.yaml'):
            with self.subTest(name=name):
                params = yaml.safe_load((ROOT/'config'/name).read_text())['/**']['ros__parameters']
                for field, leaf in (
                    ('cmd_vel_topic', 'cmd_vel'),
                    ('completion_topic', 'completion'),
                    ('controller_state_topic', 'state'),
                    ('controller_enabled_topic', 'enabled'),
                    ('controller_backend_topic', 'backend'),
                    ('terminal_replan_request_topic', 'terminal_replan_request'),
                    ('general_replan_request_topic', 'general_replan_request'),
                    ('tracking_yaw_error_topic', 'tracking_yaw_error'),
                    ('tracking_yaw_error_peak_topic', 'tracking_yaw_error_peak'),
                    ('start_service', 'start'),
                    ('stop_service', 'stop'),
                ):
                    self.assertEqual(params[field], PREFIX + leaf, f'{name}: {field}')

    def test_default_python_interface_and_backend_ids(self):
        core = (ROOT/'scripts/adaptive_pure_pursuit.py').read_text()
        nonlinear = (ROOT/'scripts/nonlinear_pose_tracker.py').read_text()
        self.assertIn('BACKEND_ID = "adaptive_pure_pursuit"', core)
        self.assertIn('BACKEND_ID = "nonlinear_pose"', nonlinear)
        self.assertIn('message.data = self.BACKEND_ID', core)
        self.assertIn('self._publish_backend()', core)
        self.assertIn('String, self.ros_config.controller_backend_topic, state_qos', core)
        self.assertIn('"navigation_controller/backend"', core)
        self.assertIn('"navigation_controller/start"', core)
        self.assertIn('"navigation_controller/stop"', core)

    def test_no_legacy_ros_endpoints_in_sources_or_configs(self):
        for directory in ('scripts', 'src', 'include', 'launch', 'config', 'rviz'):
            for path in (ROOT/directory).rglob('*'):
                if path.suffix in {'.py', '.cpp', '.hpp', '.yaml', '.rviz'}:
                    with self.subTest(path=path.relative_to(ROOT)):
                        self.assertNotIn('adaptive_pure_pursuit/', path.read_text())

    def test_velocity_safety_chain_and_manager_match(self):
        config = yaml.safe_load((ROOT/'config/navigation_bringup.yaml').read_text())
        safety = config['bringup']['safety']
        self.assertEqual(safety['raw_cmd_vel_topic'], PREFIX + 'cmd_vel_raw')
        self.assertEqual(safety['collision_filtered_cmd_vel_topic'], PREFIX + 'cmd_vel_collision_filtered')
        self.assertEqual(safety['final_cmd_vel_topic'], PREFIX + 'cmd_vel')
        manager = yaml.safe_load((ROOT/'config/global_plan_manager.yaml').read_text())
        params = manager['global_plan_manager']
        self.assertEqual(params['collision_monitor_cmd_vel_in_topic'], safety['raw_cmd_vel_topic'])
        self.assertEqual(params['collision_monitor_cmd_vel_out_topic'], safety['collision_filtered_cmd_vel_topic'])
        self.assertEqual(params['controller_completion_topic'], PREFIX + 'completion')
        self.assertEqual(params['terminal_replan_request_topic'], PREFIX + 'terminal_replan_request')
        self.assertEqual(params['general_replan_request_topic'], PREFIX + 'general_replan_request')

    def test_bringup_keys_generic(self):
        cfg = yaml.safe_load((ROOT/'config/navigation_bringup.yaml').read_text())['bringup']
        self.assertIn('controller', cfg['start'])
        self.assertIn('controller', cfg['logging'])
        self.assertNotIn('adaptive_pure_pursuit', cfg['start'])
        self.assertNotIn('adaptive_pure_pursuit', cfg['logging'])

    def test_panel_displays_only_controller_name_not_ros_configuration(self):
        panel = (ROOT/'src/adaptive_pure_pursuit_panel.cpp').read_text()
        header = (ROOT/'include/navigation_demo/adaptive_pure_pursuit_panel.hpp').read_text()
        plugin = (ROOT/'plugins_description.xml').read_text()
        rviz = (ROOT/'rviz/navigation.rviz').read_text()
        self.assertIn('Active controller: ', panel)
        self.assertIn('Nonlinear Pose Tracking', panel)
        self.assertIn('Adaptive Pure Pursuit', panel)
        self.assertIn(f'"{PREFIX}" + leaf', panel)
        for topic in ('backend', 'enabled', 'state', 'completion'):
            self.assertIn(f'"{PREFIX}{topic}"', panel)
        self.assertNotIn('QLineEdit', panel + header)
        self.assertNotIn('Controller prefix:', panel)
        self.assertIn('navigation_demo/AdaptivePurePursuitPanel', plugin)
        self.assertIn('Name: Navigation Controller', rviz)
        self.assertIn('backend_subscription_', header)


if __name__ == '__main__':
    unittest.main()
