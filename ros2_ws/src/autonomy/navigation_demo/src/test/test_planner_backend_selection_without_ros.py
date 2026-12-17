#!/usr/bin/env python3
"""Source-only selection tests for navigation_bringup.launch.py (no ROS install).

These exercise the real launch setup with mocked ROS launch modules and
planner package shares; they do not test live ROS nodes, DDS, or hardware.
Run: python3 test/test_planner_backend_selection_without_ros.py
"""
import copy
import importlib.util
import shlex
import sys
import tempfile
import types
from pathlib import Path
from unittest.mock import patch

import yaml

ROOT = Path(__file__).resolve().parents[1]
MYBOTSHOP = ROOT.parents[2] / 'mybotshop'
STACK = MYBOTSHOP / 'hsky_lidar_filtering'
GEOMETRY = MYBOTSHOP / 'hsky_robot_envelope'
SOURCE_DIRS = [str(STACK / 'hsky_self_filtering_ros'), str(ROOT),
               str(GEOMETRY), str(MYBOTSHOP / 'hsky_common')]
MODULE_NAMES = (
    'ament_index_python', 'ament_index_python.packages',
    'launch', 'launch.actions', 'launch.launch_description_sources',
    'launch.event_handlers', 'launch.substitutions', 'launch_ros',
    'launch.launch_description_sources.python_launch_file_utilities',
    'launch_ros.actions',
)
modules = {name: types.ModuleType(name) for name in MODULE_NAMES}
if importlib.util.find_spec('rclpy') is None:
    # Source-only tests use absolute and relative names. In a Humble shell
    # leave validation and expansion to the installed ROS bindings.
    def validate_full_topic_name(name):
        if not name.startswith('/') or '//' in name:
            raise ValueError(name)

    modules['rclpy.exceptions'] = types.SimpleNamespace(InvalidTopicNameException=ValueError)
    modules['rclpy.validate_full_topic_name'] = types.SimpleNamespace(validate_full_topic_name=validate_full_topic_name)
    modules['rclpy.expand_topic_name'] = types.SimpleNamespace(
        expand_topic_name=lambda topic, node, namespace: str(Path(namespace) / topic))


class Fake:
    def __init__(self, *args, **kwargs):
        self.args = args
        self.kwargs = kwargs


for name in ('LaunchContext', 'LaunchDescription'):
    setattr(modules['launch'], name, type(name, (Fake,), {}))
for name in ('DeclareLaunchArgument', 'ExecuteProcess', 'GroupAction', 'IncludeLaunchDescription',
             'OpaqueFunction', 'RegisterEventHandler', 'SetEnvironmentVariable'):
    setattr(modules['launch.actions'], name, type(name, (Fake,), {}))
modules['launch.launch_description_sources'].PythonLaunchDescriptionSource = Fake
modules['launch.event_handlers'].OnShutdown = Fake
modules['launch_ros.actions'].Node = type('Node', (Fake,), {})
modules['launch_ros.actions'].SetRemap = Fake


class LaunchConfiguration:
    def __init__(self, key):
        self.key = key

    def perform(self, context):
        return context.get(self.key, "" if self.key in {
            "config_file", "obstacle_cloud_topic", "post_fusion_cleanup_config", "mola_output_namespace",
        } else "__config__")


modules['launch.substitutions'].LaunchConfiguration = LaunchConfiguration
modules['launch.substitutions'].LaunchLogDir = Fake
MOCK_PACKAGE_SHARES = {}
modules['ament_index_python.packages'].get_package_share_directory = (
    lambda package: str(ROOT if package == 'navigation_demo'
                        else GEOMETRY if package == 'hsky_robot_envelope'
                        else STACK / package if (STACK / package).is_dir()
                        else MOCK_PACKAGE_SHARES.get(package, ROOT)))

def load_launch_module(filename):
    spec = importlib.util.spec_from_file_location(str(filename), filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


modules[
    'launch.launch_description_sources.python_launch_file_utilities'
].load_python_launch_file_as_module = load_launch_module
ASTAR_PARAMS = {
    'global_frame': 'map', 'robot_frame': 'base_footprint',
    'grid_source': 'octomap',
    'planner_service': 'simple_astar_planner_node/make_plan_to',
    'append_exact_goal': True,
    }
LATTICE_PARAMS = {
    'global_frame': 'map', 'robot_frame': 'base_footprint',
    'grid_source': 'octomap',
    'grid_topic': 'navigation/octomap/projected_map',
    'planner_service': 'husky_state_lattice_planner_node/make_plan_to',
    'append_exact_goal': True,
    'max_exact_goal_append_distance': 0.075,
    'footprint_padding': 0.025,
}


def assert_rejected(call, message):
    try:
        call()
    except RuntimeError as exc:
        assert message in str(exc), (message, str(exc))
    else:
        raise AssertionError(f'Expected rejection: {message}')


def main():
    # Keep launch mocks out of other packages during multi-package pytest runs.
    with patch.dict(sys.modules, modules), patch.object(sys, 'path', SOURCE_DIRS + sys.path):
        bringup = load_launch_module(ROOT / 'launch/navigation_bringup.launch.py')
        check_backends(bringup)


def check_backends(bringup):
    with tempfile.TemporaryDirectory() as temp:
        directory = Path(temp)
        pkg_paths = {}
        for package, filename, node, params in (
            ('simple_astar_planner', 'simple_astar', 'simple_astar_planner_node', ASTAR_PARAMS),
            ('husky_state_lattice_planner', 'state_lattice', 'husky_state_lattice_planner_node', LATTICE_PARAMS),
        ):
            share = directory / package
            (share / 'config').mkdir(parents=True)
            (share / 'launch').mkdir()
            (share / 'config' / f'{filename}.yaml').write_text(
                yaml.safe_dump({node: {'ros__parameters': params}}))
            (share / 'launch' / f'{filename}.launch.py').write_text('# mocked external planner launch\n')
            pkg_paths[package] = share

        MOCK_PACKAGE_SHARES.update(pkg_paths)
        base = yaml.safe_load((ROOT / 'config/navigation_bringup.yaml').read_text())
        cases = 0

        # The platform supplies the localization, mapping and full Safety inputs.
        mola = yaml.safe_load((ROOT / 'config/mola_config.yaml').read_text())
        octomap = yaml.safe_load((ROOT / 'config/octomap_config.yaml').read_text())
        downsampled = 'sensors/lidar/ouster/points_downsampled'
        assert mola['mola']['lidar_topic_name'] == downsampled
        assert octomap['octomap']['input_cloud_topic'] == downsampled
        assert base['bringup']['shared_map']['input_cloud_topic'] == downsampled
        assert base['bringup']['safety']['collision_monitor_pointcloud_topic'] == ''
        cases += 1

        def run(config, extra=None):
            file = directory / 'case.yaml'
            file.write_text(yaml.safe_dump(config))
            return bringup._launch_setup({'config_file': str(file), **(extra or {})})

        def selected_info(actions):
            managers = [a for a in actions if isinstance(a, modules['launch_ros.actions'].Node)
                        and a.kwargs.get('executable') == 'global_plan_manager']
            assert len(managers) == 1, f'Expected one manager, got {len(managers)}'
            manager_parameters = managers[0].kwargs['parameters'][0]
            assert manager_parameters['collision_footprint_front'] == 0.55
            assert manager_parameters['collision_footprint_rear'] == 0.66
            assert manager_parameters['collision_footprint_half_width'] == 0.405
            service = manager_parameters['planner_service']
            included_launches = []
            for a in actions:
                if isinstance(a, modules['launch.actions'].IncludeLaunchDescription):
                    included_launches.append(str(a.args[0].args[0]))
            selected = [path for path in included_launches
                        if path.endswith(('simple_astar.launch.py', 'state_lattice.launch.py'))]
            assert len(selected) == 1, f'Expected exactly one planner launch, got {selected}'
            return service, selected[0]

        for backend, service, suffix in (
            ('simple_astar', ASTAR_PARAMS['planner_service'], 'simple_astar.launch.py'),
            ('state_lattice', LATTICE_PARAMS['planner_service'], 'state_lattice.launch.py'),
        ):
            cfg = copy.deepcopy(base)
            cfg['bringup']['planner']['backend'] = backend
            actual, launchfile = selected_info(run(cfg))
            assert actual == service, (actual, service)
            assert launchfile.endswith(suffix), launchfile
            cases += 1

        # Command-line override must supersede only backend selection, not services.
        actual, launchfile = selected_info(run(base, {'planner_backend': 'state_lattice'}))
        assert actual == LATTICE_PARAMS['planner_service']
        assert launchfile.endswith('state_lattice.launch.py')
        cases += 1

        cfg = copy.deepcopy(base)
        cfg['bringup']['planner']['backend'] = 'smac'
        assert_rejected(lambda: run(cfg), 'Invalid bringup.planner.backend')
        cases += 1

        # A stale standalone manager default must not override selected backend.
        bad_manager = directory / 'bad_manager.yaml'
        bad_manager.write_text((ROOT / 'config/global_plan_manager.yaml').read_text().replace(
            'planner_service: simple_astar_planner_node/make_plan_to',
            'planner_service: wrong/service'))
        for backend, expected in (
            ('simple_astar', ASTAR_PARAMS['planner_service']),
            ('state_lattice', LATTICE_PARAMS['planner_service']),
        ):
            cfg = copy.deepcopy(base)
            cfg['bringup']['planner']['backend'] = backend
            cfg['bringup']['configs']['global_plan_manager'] = str(bad_manager)
            service, _ = selected_info(run(cfg))
            assert service == expected
            cases += 1

        # Backend-specific footprint, endpoint metadata, map, and frame contracts.
        lattice_config = pkg_paths['husky_state_lattice_planner'] / 'config/state_lattice.yaml'
        original = lattice_config.read_text()
        def bad_lattice(param, value, message):
            raw = yaml.safe_load(original)
            raw['husky_state_lattice_planner_node']['ros__parameters'][param] = value
            lattice_config.write_text(yaml.safe_dump(raw))
            cfg = copy.deepcopy(base)
            cfg['bringup']['planner']['backend'] = 'state_lattice'
            assert_rejected(lambda: run(cfg), message)
            lattice_config.write_text(original)

        bad_lattice('append_exact_goal', False, 'append_exact_goal=true')
        bad_lattice('max_exact_goal_append_distance', 0.12, 'exceeds the manager')
        bad_lattice('robot_frame', 'other_base', 'Planner frame disagrees')
        bad_lattice('grid_source', 'saved', 'grid_source=octomap')
        cases += 4

        # Controller-off planning retains one planner and one manager.
        cfg = copy.deepcopy(base)
        cfg['bringup']['planner']['backend'] = 'state_lattice'
        cfg['bringup']['start']['controller'] = False
        actual, launchfile = selected_info(run(cfg))
        assert actual == LATTICE_PARAMS['planner_service'] and launchfile.endswith('state_lattice.launch.py')
        cases += 1

        # Both backends consume the same external sensor topics in full Safety.
        for platform in ('sim', 'real'):
            actions = run(base, {'mode': platform, 'safety_mode': 'full'})
            includes = {Path(action.args[0].args[0]).name: dict(action.kwargs['launch_arguments'])
                        for action in actions
                        if isinstance(action, modules['launch.actions'].IncludeLaunchDescription)}
            assert set(includes) == {
                'mola_mapping.launch.py',
                'simple_astar.launch.py'}
            assert includes['mola_mapping.launch.py']['lidar_topic_name'] == downsampled
            octomap, = [action for action in actions if action.kwargs.get('name') == 'octomap_server']
            assert dict(octomap.kwargs['remappings'])['cloud_in'] == downsampled
            monitor, = [action for action in actions if action.kwargs.get('name') == 'collision_monitor']
            limiter, = [action for action in actions if action.kwargs.get('name') == 'safety_release_limiter']
            assert monitor.kwargs['parameters'][-1]['fused_lidar.topic'] == 'sensors/lidar/fused/points_obstacles'
            assert limiter.kwargs['parameters'][-1]['obstacle_cloud_topic'] == 'sensors/lidar/fused/points_obstacles'
            cases += 1

        # MuJoCo changes only the MOLA sensor defaults, not the clock mode,
        # shared mapping policy, controller input, or command ownership.
        mola_wrapper = load_launch_module(ROOT / 'launch/mola_mapping.launch.py')
        upstream_share = directory / 'mola_lidar_odometry'
        (upstream_share / 'ros2-launchs').mkdir(parents=True)
        (upstream_share / 'ros2-launchs/ros2-lidar-odometry.launch.py').touch()
        MOCK_PACKAGE_SHARES['mola_lidar_odometry'] = upstream_share

        def mola_arguments(actions):
            include, = [a for a in actions
                        if isinstance(a, modules['launch.actions'].IncludeLaunchDescription)
                        and Path(a.args[0].args[0]).name == 'mola_mapping.launch.py']
            return dict(include.kwargs['launch_arguments'])

        # Launch without overrides and check the clock and namespace passed to MOLA.
        defaults = mola_arguments(run(base))
        assert defaults['mode'] == 'sim'
        assert base['bringup']['sim_backend'] == 'gazebo'
        assert Path(defaults['config_file']).name == 'mola_config.yaml'
        assert defaults['namespace'] == 'husky'
        assert defaults['use_namespace'] == defaults['use_namespaced_tf'] == 'true'
        assert base['bringup']['use_sim_time'] == 'auto'
        assert defaults['use_sim_time'] == mola_wrapper.AUTO
        cases += 1

        for mode, backend, expected in (
            ('real', None, 'mola_config.yaml'),
            ('sim', None, 'mola_config.yaml'),
            ('sim', 'gazebo', 'mola_config.yaml'),
            ('sim', 'mujoco', 'mola_config_mujoco.yaml'),
        ):
            for override in (None, 'full'):
                args = {'mode': mode}
                if override:
                    args['safety_mode'] = override
                safety = override or ('full' if mode == 'real' else 'direct')
                if backend:
                    args['sim_backend'] = backend
                actions = run(base, args)
                selected = mola_arguments(actions)
                assert Path(selected['config_file']).name == expected
                assert selected['mode'] == mode
                assert selected['namespace'] == 'husky'
                assert selected['use_namespaced_tf'] == 'true'
                assert selected['lidar_topic_name'] == downsampled
                [group] = mola_wrapper._launch_setup(selected)
                include, = [a for a in group.kwargs['actions']
                            if isinstance(a, modules['launch.actions'].IncludeLaunchDescription)]
                upstream = dict(include.kwargs['launch_arguments'])
                assert upstream['use_sim_time'] == str(mode == 'sim')
                assert upstream['odom_topic_name'] == ''
                assert upstream['forward_ros_tf_odom_to_mola'] == 'True'
                assert upstream['publish_localization_following_rep105'] == 'True'
                assert upstream['use_state_estimator'] == 'False'
                assert upstream['mola_tf_base_link'] == 'base_forward_link'
                assert upstream['mola_bridge_odometry_frame'] == 'odom'
                assert upstream['use_namespace'] == 'true'
                assert upstream['use_namespaced_tf'] == 'true'
                assert upstream['use_imu_for_lio'] == str(backend != 'mujoco')
                assert upstream['imu_gravity_correction'] == str(backend != 'mujoco')
                assert upstream['mola_deskew_method'] == ('MotionCompensationMethod::None'
                                                         if backend == 'mujoco'
                                                         else 'MotionCompensationMethod::Linear')
                env = {a.kwargs['name']: a.kwargs['value'] for a in group.kwargs['actions']
                       if isinstance(a, modules['launch.actions'].SetEnvironmentVariable)}
                if backend == 'mujoco':
                    assert env['MOLA_IGNORE_NO_POINT_STAMPS'] == 'true'
                else:
                    assert 'MOLA_IGNORE_NO_POINT_STAMPS' not in env
                assert env['MOLA_TF_FOOTPRINT_LINK'] == ''
                assert env['MOLA_MINIMUM_ICP_QUALITY'] == str(mola['mola_pipeline']['minimum_icp_quality'])
                grid, = [a for a in actions if a.kwargs.get('name') == 'conservative_occupancy_grid']
                assert grid.kwargs['parameters'][0]['unknown_is_obstacle'] is (mode == 'real')
                manager, = [a for a in actions if a.kwargs.get('name') == 'global_plan_manager']
                assert manager.kwargs['parameters'][0]['grid_unknown_is_obstacle'] is (mode == 'real')
                controller, = [a for a in actions if a.kwargs.get('name') == 'navigation_controller']
                from hsky_self_filtering_ros.topic_contract import ros_parameter_overrides
                effective = ros_parameter_overrides(Path(controller.kwargs['parameters'][0]), 'navigation_controller', 'husky')
                effective.update(controller.kwargs['parameters'][-1])
                assert effective['odom_topic'] == 'localization/odometry'
                assert effective['rotation_unknown_is_obstacle'] is (mode == 'real')
                assert effective['enabled_at_startup'] is False
                names = {action.kwargs.get('name') for action in actions}
                if safety == 'direct':
                    assert not {'collision_monitor', 'safety_release_limiter'} & names
                    assert controller.kwargs['parameters'][-1]['cmd_vel_topic'] == 'navigation_controller/cmd_vel'
                else:
                    assert 'collision_monitor' in names
                    assert effective['cmd_vel_topic'] == 'navigation_controller/cmd_vel_raw'
                    limiter, = [a for a in actions if a.kwargs.get('name') == 'safety_release_limiter']
                    assert limiter.kwargs['parameters'][-1]['output_topic'] == 'navigation_controller/cmd_vel'
                cases += 1

        # A copied simulation profile must not silently weaken real navigation.
        cfg = copy.deepcopy(base)
        cfg['bringup']['mode'] = 'real'
        cfg['bringup']['planner']['backend'] = 'state_lattice'
        for unsafe in ('direct', 'limiter'):
            assert_rejected(lambda: run(cfg, {'safety_mode': unsafe}), 'requires safety_mode=full')
        cfg['bringup']['safety']['mode'] = 'direct'
        assert_rejected(lambda: run(cfg), 'requires safety_mode=full')
        actions = run(cfg, {'start_controller': 'false'})
        assert not any(a.kwargs.get('name') == 'navigation_controller' for a in actions)
        grid, = [a for a in actions if a.kwargs.get('name') == 'conservative_occupancy_grid']
        assert grid.kwargs['parameters'][0]['unknown_is_obstacle'] is True
        cfg['bringup']['shared_map']['conservative_grid']['unknown_is_obstacle'] = False
        assert_rejected(lambda: run(cfg, {'safety_mode': 'full'}), 'unknown_is_obstacle')
        assert_rejected(lambda: run(cfg, {'start_controller': 'false'}), 'unknown_is_obstacle')
        cases += 6

        # YAML backend defaults and explicit config paths retain precedence.
        cfg = copy.deepcopy(base)
        cfg['bringup'].update(mode='sim', sim_backend='mujoco', namespace='test_robot')
        selected = mola_arguments(run(cfg))
        assert Path(selected['config_file']).name == 'mola_config_mujoco.yaml'
        assert selected['namespace'] == 'test_robot'
        assert Path(mola_arguments(run(cfg, {'sim_backend': 'gazebo'}))['config_file']).name == 'mola_config.yaml'
        cfg['bringup']['configs']['mola'] = 'mola_config.yaml'
        assert Path(mola_arguments(run(cfg))['config_file']).name == 'mola_config.yaml'
        cfg['bringup']['configs']['mola'] = 'package://navigation_demo/config/mola_config_mujoco.yaml'
        assert Path(mola_arguments(run(cfg, {'sim_backend': 'gazebo'}))['config_file']).name == 'mola_config_mujoco.yaml'
        assert_rejected(lambda: run(base, {'mode': 'real', 'sim_backend': 'mujoco'}), 'requires mode=sim')
        assert_rejected(lambda: run(base, {'mode': 'sim', 'sim_backend': 'invalid'}), 'sim_backend must be')
        cases += 6

        # Verify the overlay inherits the shared tuning without rewriting it.
        merged = mola_wrapper._load_yaml(str(ROOT / 'config/mola_config_mujoco.yaml'))
        expected = copy.deepcopy(mola)
        expected['mola'].update(use_imu_for_lio=False, imu_gravity_correction=False,
                                mola_deskew_method='MotionCompensationMethod::None')
        expected['mola_pipeline']['ignore_no_point_stamps'] = True
        assert merged == expected
        overlay = directory / 'invalid_overlay.yaml'
        overlay.write_text('base_config: missing.yaml\nmola: {}\n')
        assert_rejected(lambda: mola_wrapper._load_yaml(str(overlay)), 'Config file does not exist')
        overlay.write_text('base_config: invalid_overlay.yaml\nmola: {}\n')
        assert_rejected(lambda: mola_wrapper._load_yaml(str(overlay)), 'Nested MOLA base_config')
        overlay.write_text(f'base_config: {ROOT / "config/mola_config.yaml"}\nmola: []\n')
        assert_rejected(lambda: mola_wrapper._load_yaml(str(overlay)), "'mola:' must be a mapping")
        cases += 4

        # A retired config must not silently discard enabled filters or a custom footprint.
        cfg = copy.deepcopy(base)
        cfg['bringup']['real_sensor_processing'] = {'lidar_fusion': True}
        assert_rejected(lambda: run(cfg), 'bringup.configs.robot_envelope')
        cases += 1

        custom_envelope = directory / 'custom_envelope.yaml'
        definition = yaml.safe_load((GEOMETRY / 'config/robot_envelope.yaml').read_text())
        definition['robot_envelope']['bounds']['xmax'] = 0.75
        custom_envelope.write_text(yaml.safe_dump(definition))
        cfg = copy.deepcopy(base)
        cfg['bringup']['configs']['robot_envelope'] = str(custom_envelope)
        for backend in ('simple_astar', 'state_lattice'):
            actions = run(cfg, {'planner_backend': backend})
            consumers = {Path(action.args[0].args[0]).name: dict(action.kwargs['launch_arguments'])
                         for action in actions
                         if isinstance(action, modules['launch.actions'].IncludeLaunchDescription)
                         and 'robot_envelope_config_file' in dict(action.kwargs['launch_arguments'])}
            assert set(consumers) == {backend + '.launch.py'}
            assert all(args['robot_envelope_config_file'] == str(custom_envelope)
                       for args in consumers.values())
            manager, = [action for action in actions
                        if isinstance(action, modules['launch_ros.actions'].Node)
                        and action.kwargs['name'] == 'global_plan_manager']
            assert manager.kwargs['parameters'][0]['collision_footprint_front'] == 0.8
            controller, = [a for a in actions if a.kwargs.get('name') == 'navigation_controller']
            assert controller.kwargs['parameters'][-1]['rotation_footprint_front'] == 0.8
            cases += 1

        cfg = copy.deepcopy(base)
        cfg['bringup']['monitoring']['topic_rate_monitor']['enabled'] = True
        monitor_processes = [action for action in run(cfg)
                             if isinstance(action, modules['launch.actions'].ExecuteProcess)
                             and 'topic_rate_monitor.py' in action.kwargs.get('cmd', [])]
        assert len(monitor_processes) == 1
        assert monitor_processes[0].kwargs['cmd'][:4] == [
            'ros2', 'run', 'hsky_self_filtering_ros', 'topic_rate_monitor.py']
        cases += 1

        for key, title, consumer in (
            ('global_plan_manager', 'GlobalPlanManager', 'global_plan_manager'),
            ('octomap', 'OctoMap', 'shared_map'),
            ('robot_envelope', 'Robot envelope', 'global_plan_manager'),
        ):
            cfg = copy.deepcopy(base)
            cfg['bringup']['start'].update({
                'mola': True, 'global_plan_manager': False, 'shared_map': False,
                'planner': False, 'controller': False,
            })
            cfg['bringup']['configs'][key] = str(directory / 'missing.yaml')
            [mola_action] = run(cfg)
            assert Path(mola_action.args[0].args[0]).name == 'mola_mapping.launch.py'
            cfg['bringup']['start'][consumer] = True
            assert_rejected(lambda: run(cfg), f'{title} config: expected a file')
            cases += 1

        cfg = copy.deepcopy(base)
        cfg['bringup']['start']['mola'] = False
        cfg['bringup']['configs']['mola'] = str(directory / 'missing.yaml')
        assert selected_info(run(cfg))[0] == ASTAR_PARAMS['planner_service']
        cfg['bringup']['start']['mola'] = True
        assert_rejected(lambda: run(cfg), 'MOLA config: expected a file')
        cases += 1

        # The selected raw topic reaches the publisher and its consumer.
        cfg = copy.deepcopy(base)
        raw_grid = 'audit/custom_raw'
        cfg['bringup']['shared_map']['raw_grid_topic'] = raw_grid
        actions = run(cfg)
        octomap_server, = [
            action for action in actions if action.kwargs.get('name') == 'octomap_server'
        ]
        grid_adapter, = [
            action for action in actions
            if isinstance(action, modules['launch_ros.actions'].Node)
            and action.kwargs['executable'] == 'conservative_occupancy_grid'
        ]
        assert dict(octomap_server.kwargs['remappings'])['projected_map'] == raw_grid
        assert grid_adapter.kwargs['parameters'][0]['input_topic'] == raw_grid
        cfg['bringup']['shared_map']['raw_grid_topic'] = '~/private_grid'
        assert_rejected(lambda: run(cfg), 'bringup.shared_map.raw_grid_topic')
        cases += 2

        # The producer's selected interfaces reach all consumers and the RViz remaps.
        cfg = copy.deepcopy(base)
        manager_file = directory / "custom_manager.yaml"
        manager_yaml = yaml.safe_load((ROOT / "config/global_plan_manager.yaml").read_text())
        manager_yaml["global_plan_manager"].update(
            mission_goal_topic="test/goal",
            global_plan_topic="test/plan",
            collision_monitor_replanning_enabled=True,
            collision_monitor_release_gate_enabled=True,
            collision_monitor_protective_hold_topic="test/hold",
        )
        manager_file.write_text(yaml.safe_dump(manager_yaml))
        controller_file = directory / "custom_controller.yaml"
        original_controller = yaml.safe_load((ROOT / "config/adaptive_pure_pursuit.yaml").read_text())
        original_controller["/husky/navigation_controller"] = {"ros__parameters": {
            "start_service": "test/start",
            "stop_service": "test/stop",
            "completion_topic": "test/completion",
        }}
        controller_file.write_text(yaml.safe_dump(original_controller))
        cfg["bringup"]["configs"].update(
            global_plan_manager=str(manager_file), adaptive_pure_pursuit=str(controller_file),
        )
        cfg["bringup"]["safety"].update(
            mode="full", raw_cmd_vel_topic="test/raw", collision_filtered_cmd_vel_topic="test/safe",
        )
        cfg["bringup"]["visualization"].update(navigation_rviz=True, goal_topic="test/old_viewer_goal")
        actions = run(cfg)
        manager, = [item for item in actions if item.kwargs.get("name") == "global_plan_manager"]
        manager_params = manager.kwargs["parameters"][0]
        assert manager_params["mission_goal_topic"] == "test/goal"
        assert manager_params["global_plan_topic"] == "test/plan"
        assert manager_params["controller_completion_topic"] == "test/completion"
        assert manager_params["collision_monitor_cmd_vel_in_topic"] == "test/raw"
        assert manager_params["collision_monitor_cmd_vel_out_topic"] == "test/safe"
        controller, = [item for item in actions if item.kwargs.get("name") == "navigation_controller"]
        controller_params = controller.kwargs["parameters"][-1]
        assert controller_params["global_plan_topic"] == "test/plan"
        assert controller_params["start_service"] == "test/start"
        assert controller_params["stop_service"] == "test/stop"
        limiter, = [item for item in actions if item.kwargs.get("name") == "safety_release_limiter"]
        assert limiter.kwargs["parameters"][-1]["protective_hold_topic"] == "test/hold"
        rviz, = [item for item in actions if item.kwargs.get("name") == "navigation_rviz"]
        rviz_remaps = dict(rviz.kwargs["remappings"])
        assert rviz_remaps["navigation/goal_pose"] == "test/goal"
        assert rviz_remaps["navigation_controller/start"] == "test/start"
        assert rviz_remaps["navigation_controller/stop"] == "test/stop"
        assert rviz_remaps["navigation_controller/completion"] == "test/completion"
        cfg["bringup"]["interfaces"] = {"start_service": "/test/override_start"}
        actions = run(cfg)
        rviz, = [item for item in actions if item.kwargs.get("name") == "navigation_rviz"]
        assert dict(rviz.kwargs["remappings"])["navigation_controller/start"] == "/test/override_start"
        cases += 2

        # Both caller types use the same terminal and process-group setup.
        uri = 'a path with spaces and a "quote"'
        launch_file = ROOT / 'launch/navigation_controller.launch.py'
        pgid_file = directory / 'process group'
        for terminal, flags in (
            ('gnome-terminal', ['--wait', '--title', 'test', '--']),
            ('xterm', ['-T', 'test', '-e']),
            ('konsole', ['-p', 'tabtitle=test', '-e']),
        ):
            launch_action = bringup._subsystem_action(
                'separate', 'test', launch_file, {'config_file': uri}, terminal, pgid_file
            )
            command = launch_action.kwargs['cmd']
            assert command[:-1] == [terminal, *flags, 'bash', '-lc']
            shell = shlex.split(command[-1])
            assert shell[:5] == ['exec', 'setsid', '--wait', 'bash', '-lc']
            assert shlex.split(shell[-1].rsplit('exec ', 1)[1]) == [
                'ros2', 'launch', 'navigation_demo', launch_file.name, 'config_file:=' + uri
            ]
            cases += 1

        def resolve_launch_actions(filename, overrides):
            spec = importlib.util.spec_from_file_location(filename, ROOT / 'launch' / filename)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            arguments = {
                item.args[0]: item.kwargs['default_value']
                for item in module.generate_launch_description().args[0]
                if isinstance(item, modules['launch.actions'].DeclareLaunchArgument)
            }
            context = types.SimpleNamespace(launch_configurations={**arguments, **overrides})
            return module._launch_setup(context)

        # A standalone controller must resolve the same mode defaults as bringup.
        launch = 'navigation_controller.launch.py'
        for mode in ('real', 'sim'):
            actions = resolve_launch_actions(launch, {'mode': mode})
            nodes = {a.kwargs.get('name'): a for a in actions}
            params = nodes['navigation_controller'].kwargs['parameters'][-1]
            assert ('collision_monitor' in nodes) is (mode == 'real')
            assert ('safety_release_limiter' in nodes) is (mode == 'real')
            if mode == 'real':
                assert params['rotation_unknown_is_obstacle'] is True
                assert params['cmd_vel_topic'] == 'navigation_controller/cmd_vel_raw'
            else:
                assert params['cmd_vel_topic'] == 'navigation_controller/cmd_vel'
            cases += 1
        for unsafe in ('direct', 'limiter'):
            assert_rejected(lambda: resolve_launch_actions(launch, {
                'mode': 'real', 'safety_mode': unsafe,
            }), 'requires safety_mode=full')
        assert_rejected(lambda: resolve_launch_actions(launch, {
            'mode': 'real', 'rotation_unknown_is_obstacle': 'false',
        }), 'requires rotation_unknown_is_obstacle=true')
        cases += 3

        custom_footprint = 'audit/custom_footprint'
        for backend, executable in (
            ('adaptive_pure_pursuit', 'adaptive_pure_pursuit.py'),
            ('nonlinear_pose', 'nonlinear_pose_tracker.py'),
        ):
            for mode in ('direct', 'limiter', 'full'):
                actions = resolve_launch_actions('navigation_controller.launch.py', {
                    'controller_backend': backend,
                    'safety_mode': mode,
                    'collision_monitor_footprint_topic': custom_footprint,
                    **({'collision_monitor_config': str(directory / 'disabled-monitor.yaml')}
                       if mode != 'full' else {}),
                })
                controller, = [
                    item for item in actions
                    if item.kwargs.get('name') == 'navigation_controller'
                ]
                assert controller.kwargs['executable'] == executable
                safety = [
                    item for item in actions if item.kwargs.get('name') in {
                        'collision_monitor', 'lifecycle_manager_collision_monitor', 'safety_release_limiter',
                    }
                ]
                if mode == 'direct':
                    assert not safety
                else:
                    assert [item.kwargs['name'] for item in safety] == (
                        ['collision_monitor', 'lifecycle_manager_collision_monitor', 'safety_release_limiter']
                        if mode == 'full' else ['safety_release_limiter']
                    )
                    limiter = safety[-1].kwargs['parameters'][-1]
                    assert limiter['input_topic'] == (
                        'navigation_controller/cmd_vel_collision_filtered' if mode == 'full'
                        else 'navigation_controller/cmd_vel_raw'
                    )
                    assert limiter['output_topic'] == 'navigation_controller/cmd_vel'
                    if mode == 'full':
                        monitor = safety[0].kwargs['parameters'][-1]
                        assert monitor['FootprintApproach.footprint_topic'] == custom_footprint
                cases += 1

        standalone = resolve_launch_actions('collision_monitor.launch.py', {'footprint_topic': custom_footprint})
        assert standalone[0].kwargs['parameters'][-1]['FootprintApproach.footprint_topic'] == custom_footprint
        assert_rejected(
            lambda: resolve_launch_actions('collision_monitor.launch.py', {
                'collision_monitor_cmd_vel_out_topic': '~/private'
            }),
            'must resolve to the same topic',
        )
        cases += 2

        cfg = copy.deepcopy(base)
        cfg['bringup']['configs']['robot_envelope'] = (
            'package://hsky_robot_envelope/config/robot_envelope.yaml'
        )
        actions = run(cfg)
        assert any(a.kwargs.get('name') == 'navigation_controller' for a in actions)
        standalone = resolve_launch_actions('navigation_controller.launch.py', {
            'robot_envelope_config_file': cfg['bringup']['configs']['robot_envelope'],
            'safety_mode': 'full',
        })
        assert any(a.kwargs.get('name') == 'collision_monitor' for a in standalone)
        cases += 2

        # Both public entries reject private mux-facing names.
        cfg = copy.deepcopy(base)
        cfg['bringup']['safety']['final_cmd_vel_topic'] = '~/experiment_speed'
        assert_rejected(lambda: run(cfg), 'shared ROS topic')
        assert_rejected(
            lambda: resolve_launch_actions('navigation_controller.launch.py', {
                'cmd_vel_topic': '~/experiment_speed', 'safety_mode': 'direct'
            }),
            'shared ROS topic',
        )
        cases += 2

        for final in ('test/final_velocity', '/audit/final_velocity'):
            for safety_mode in ('direct', 'limiter', 'full'):
                actions = resolve_launch_actions('navigation_controller.launch.py', {
                    'safety_mode': safety_mode, 'final_cmd_vel_topic': final,
                })
                publisher_name, parameter = (
                    ('navigation_controller', 'cmd_vel_topic') if safety_mode == 'direct'
                    else ('safety_release_limiter', 'output_topic')
                )
                publisher, = [a for a in actions if a.kwargs.get('name') == publisher_name]
                assert publisher.kwargs['parameters'][-1][parameter] == final
                cases += 1

        cfg = copy.deepcopy(base)
        cfg['bringup']['visualization'].update(navigation_rviz=True, local_obstacles_topic="")
        cfg['bringup']['shared_map'].update(
            raw_grid_topic='test/raw_grid', planner_grid_topic='test/planner_grid'
        )
        actions = run(cfg)
        rviz, = [a for a in actions if a.kwargs.get("name") == "navigation_rviz"]
        remap = dict(rviz.kwargs["remappings"])
        assert remap["navigation/octomap/projected_map_raw"] == "test/raw_grid"
        assert remap["navigation/octomap/projected_map"] == "test/planner_grid"
        assert "sensors/lidar/fused/points_obstacles" not in remap
        rviz_config = Path(rviz.kwargs["arguments"][1])
        config_displays = yaml.safe_load(rviz_config.read_text())["Visualization Manager"]["Displays"]
        fusion, = [display for display in config_displays if display.get("Name") == "Fusion"]
        obstacles, = [display for display in fusion["Displays"] if display.get("Name") == "02 Obstacle Cloud"]
        assert not obstacles["Enabled"]
        cases += 1

        print(f'PASS: {cases} Navigation launch contract checks (ROS mocked)')


def test_planner_backend_selection():
    main()


if __name__ == '__main__':
    main()
