"""Check which robot and plugin a world requests, and reuse compiled robot assets."""

from concurrent.futures import ThreadPoolExecutor
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
import math
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_path
from hsky_mujoco import scene as scenes
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.events.process import ProcessExited, ProcessStarted
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]
spec = spec_from_file_location('mujoco_launch', ROOT / 'launch/mujoco_united.launch.py')
launch = module_from_spec(spec)
spec.loader.exec_module(launch)


def test_public_arguments_match_the_platform_profile():
    profile = yaml.safe_load((ROOT / 'config/profiles/default_sim.yaml').read_text())
    arguments = launch.generate_launch_description().get_launch_arguments()
    assert {argument.name for argument in arguments} == set(profile)
    assert tuple(profile[name] for name in ('x', 'y', 'z', 'yaw')) == scenes.DEFAULT_SPAWN
    assert profile['inertial_profile'] == 'lightweight'
    assert profile['manipulator_inertial_profile'] == 'inherit'
    assert profile['use_manipulator'] is True
    assert profile['use_manipulator_control'] is False
    assert profile['top_accessory'] == 'basket_lid'
    assert scenes.parse_lidar_noise(profile) == (0.01, 0)
    assert profile['odom_mode'] == 'ground_truth'
    assert profile['local_odom_topic'] == 'localization/odometry'
    assert profile['use_twist_mux'] is True
    mux_arg = next(argument for argument in arguments if argument.name == 'use_twist_mux')
    assert perform_substitutions(LaunchContext(), mux_arg.default_value) == 'true'


def platform_actions(context):
    """Visit launch in execution order, stopping at process, include and event boundaries."""
    def visit(actions):
        for action in actions:
            if isinstance(action, (Node, IncludeLaunchDescription, RegisterEventHandler)):
                if action.condition is None or action.condition.evaluate(context):
                    yield action
            else:
                yield from visit(action.visit(context) or ())

    return visit(launch.generate_launch_description().entities)


@pytest.mark.parametrize(('mux', 'headless'), [
    (None, 'false'), (None, 'true'),
    ('true', 'false'), ('true', 'true'),
    ('false', 'false'), ('false', 'true'),
])
def test_twist_mux_default_and_drive_panel(tmp_path, monkeypatch, mux, headless):
    standalone = tmp_path / 'scene.xml'
    standalone.write_text('<mujoco/>')
    context = LaunchContext()
    context.launch_configurations.update(world=str(standalone), use_manipulator_control='true',
                                        namespace='robot', ros_namespace='/fleet',
                                        use_rviz='false', use_lidar='false', headless=headless)
    # None deliberately leaves the argument unset to exercise the launch profile.
    if mux is not None:
        context.launch_configurations['use_twist_mux'] = mux
    enabled = mux != 'false'
    panel = enabled and headless == 'false'
    monkeypatch.setattr(launch, 'get_package_prefix', lambda _: str(tmp_path))
    startup = list(platform_actions(context))
    nodes = {a.node_executable: a for a in startup if isinstance(a, Node)}
    assert 'drive_panel' not in nodes
    assert ('twist_mux' in nodes) == enabled
    assert not any(isinstance(a, Node) and a.node_executable == 'rviz2' for a in startup)
    manager = nodes['ros2_control_node']
    manager._perform_substitutions(context)
    assert manager.expanded_node_namespace == '/fleet/robot'
    assert dict(manager.expanded_remapping_rules)['~/cmd_vel_unstamped'] == 'platform/cmd_vel_unstamped'
    started = ProcessStarted(action=manager, name='manager', cmd=['ros2_control_node'], cwd=None, env=None, pid=456)
    panels = [node for reg in startup[:startup.index(manager)] if isinstance(reg, RegisterEventHandler)
              and reg.event_handler.matches(started) for node in reg.event_handler.handle(started, context)]
    assert len(panels) == int(panel)
    if panel:
        drive, = panels
        assert drive.node_executable == 'drive_panel'
        drive._perform_substitutions(context)
        assert drive.expanded_node_namespace == '/fleet/robot'
        params, = evaluate_parameters(context, drive._Node__parameters)
        assert params['viewer_pid'] == started.pid
    if enabled:
        nodes['twist_mux']._perform_substitutions(context)
        assert nodes['twist_mux'].expanded_node_namespace == '/fleet/robot'
        remaps = dict(nodes['twist_mux'].expanded_remapping_rules)
        assert remaps.get('gazebo_teleop/cmd_vel') == ('mujoco_teleop/cmd_vel' if panel else None)
        assert remaps['cmd_vel_out'] == 'platform/cmd_vel_unstamped'


@pytest.mark.parametrize(('options', 'expected_namespace'), [
    ({}, '/husky'),
    ({'headless': 'true', 'namespace': 'robot', 'ros_namespace': '/fleet'}, '/fleet/robot'),
    ({'use_rviz': 'false'}, None),
])
def test_platform_view_starts_after_controller_activation(options, expected_namespace, tmp_path, monkeypatch):
    share_directory = launch.get_package_share_directory
    def share(package):
        assert package != 'hsky_moveit_config'
        return str(ROOT) if package == 'hsky_mujoco' else share_directory(package)

    monkeypatch.setattr(launch, 'get_package_share_directory', share)
    monkeypatch.setattr(launch, 'get_package_prefix', lambda _: str(tmp_path))
    monkeypatch.setattr(launch, 'compose_scene', lambda *args: (tmp_path / 'model.xml', None))
    context = LaunchContext()
    context.launch_configurations.update(use_lidar='false', top_accessory='basket_lid',
                                         use_twist_mux='false', twist_mux_config='/unused/mux.yaml', **options)
    startup = list(platform_actions(context))
    assert not any(isinstance(a, Node) and a.node_executable == 'rviz2' for a in startup)
    spawner, = [a for a in startup if isinstance(a, Node) and a.node_executable == 'spawner']
    context.launch_configurations.clear()  # The parent launch may have restored its scope.

    def after_spawner(status):
        event = ProcessExited(action=spawner, name='spawner', cmd=['spawner'],
                              cwd=None, env=None, pid=1, returncode=status)
        return [node for reg in startup[:startup.index(spawner)] if isinstance(reg, RegisterEventHandler)
                and reg.event_handler.matches(event) for node in reg.event_handler.handle(event, context)]

    assert after_spawner(1) == []
    if expected_namespace is None:
        assert after_spawner(0) == []
        return
    view, = after_spawner(0)
    view._perform_substitutions(context)
    assert view.node_executable == 'rviz2' and view.expanded_node_namespace == expected_namespace
    params, = evaluate_parameters(context, view._Node__parameters)
    assert params == {'use_sim_time': True}
    filename = Path(perform_substitutions(context, view.cmd[2]))
    assert filename == ROOT / 'rviz/robot.rviz'
    displays = yaml.safe_load(filename.read_text())['Visualization Manager']['Displays']
    assert not any(d['Class'].startswith('moveit_rviz_plugin/') for d in displays)
    assert {d['Name'] for d in displays} >= {'Robot Model', 'Fused obstacles', 'Task axes'}


def test_pick_table_pedestal_blocks_the_base_from_floor_to_tabletop():
    frame = ET.parse(ROOT / 'worlds/fixtures/pick_station.xml').find('./worldbody/frame')
    top = frame.find("geom[@name='pick_table']")
    pedestal = frame.find("geom[@name='table_pedestal']")
    # The base and bumper use the default contact bit (1).
    assert (int(pedestal.get('contype', '1')) | int(pedestal.get('conaffinity', '1'))) & 1
    floor_to_frame = float(frame.attrib['pos'].split()[2])
    center = float(pedestal.attrib['pos'].split()[2])
    half_height = float(pedestal.attrib['size'].split()[2])
    assert floor_to_frame + center - half_height == pytest.approx(0, abs=1e-6)
    tabletop_underside = float(top.get('pos', '0 0 0').split()[2]) - float(top.attrib['size'].split()[2])
    assert center + half_height == pytest.approx(tabletop_underside)


@pytest.mark.parametrize(('world_name', 'plugins'), [
    ('scene.xml', ['mock_components/GenericSystem']),
    ('scene.mjb', ['mujoco_ros2_control/MujocoSystemInterface', 'mock_components/GenericSystem']),
])
def test_standalone_world_rejects_an_incompatible_robot_description(tmp_path, monkeypatch, world_name, plugins):
    world = tmp_path / world_name
    world.write_text('<mujoco/>')  # The launch treats compiled models as opaque.
    robot = ET.Element('robot', name='custom')
    for i, plugin in enumerate(plugins):
        system = ET.SubElement(robot, 'ros2_control', name=f'system_{i}', type='system')
        ET.SubElement(ET.SubElement(system, 'hardware'), 'plugin').text = plugin
    description = tmp_path / 'custom.urdf'
    ET.ElementTree(robot).write(description)
    monkeypatch.setattr(launch, 'get_package_prefix', lambda _: str(tmp_path))
    context = LaunchContext()
    context.launch_configurations.update(world=str(world), use_manipulator_control='true',
                                         description_file=str(description))

    with pytest.raises(RuntimeError, match='description_file must provide one MuJoCo ros2_control hardware system'):
        list(platform_actions(context))


def test_plugin_and_arm_profile_come_from_world_contents(tmp_path):
    worlds = ROOT / 'worlds'
    plugin = 'hsky_mujoco/PickSceneObserver'
    for name in ('tabletop', 'cafe_pick_place'):
        assert scenes.read_world(name, ROOT) == (worlds / f'{name}.xml', True, plugin, 'precise', {})
    assert scenes.read_world('cafe', ROOT) == (worlds / 'cafe.xml', True, '', '', {})
    assert scenes.read_world('', ROOT) == (worlds / 'ground.xml', True, '', '', {})

    path = tmp_path / 'workshop.xml'
    world = ET.parse(worlds / 'fixtures/pick_station.xml')
    world.write(path)
    assert scenes.read_world(str(path), ROOT) == (path, True, plugin, 'precise', {})

    # A complete scene can use the same plugin without composing a second Husky.
    world.getroot().tag = 'mujoco'
    world.write(path)
    assert scenes.read_world(str(path), ROOT) == (path, False, plugin, 'precise', {})

    config = world.find('custom')
    config.remove(config.find("text[@name='hsky_pick_scene_plugin']"))
    world.write(path)
    assert scenes.read_world(str(path), ROOT) == (path, False, '', 'precise', {})


@pytest.mark.parametrize('name', ['obstacle_field', 'narrow_corridor', 'slalom', 'pillar_field', 'mini_rooms'])
def test_shared_navigation_world_alias(name):
    path = get_package_share_path('hsky_worlds') / 'mujoco/scenes' / f'{name}.xml'
    expected = scenes.World(path.resolve(), True, '', '', {})
    assert scenes.read_world(name, ROOT) == expected
    assert scenes.read_world(f'package://hsky_worlds/mujoco/scenes/{name}.xml', ROOT) == expected


def test_nested_world_includes_carry_plugin_and_profile(tmp_path):
    wrapper = tmp_path / 'scene.xml'
    workshop = tmp_path / 'subdir/workshop.xml'
    workshop.parent.mkdir()
    workshop.write_text('<mujocoinclude><include file="assets/tabletop.xml"/></mujocoinclude>')
    for name in ('tabletop.xml', 'ground.xml', 'fixtures/pick_station.xml'):
        target = workshop.parent / 'assets' / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes((ROOT / 'worlds' / name).read_bytes())
    wrapper.write_text('<mujoco><include file="subdir/workshop.xml"/></mujoco>')
    assert scenes.read_world(str(wrapper), ROOT) == (
        wrapper, False, 'hsky_mujoco/PickSceneObserver', 'precise', {})
    (workshop.parent / 'assets/ground.xml').unlink()
    with pytest.raises(RuntimeError, match=r'world XML .*assets/ground.xml'):
        scenes.read_world(str(wrapper), ROOT)


@pytest.mark.parametrize(('filename', 'backend'), [('lidars_gpu.xml', 'gpu'), ('lidars.xml', 'cpu')])
def test_standalone_model_only_starts_sources_declared_in_its_mjcf(tmp_path, filename, backend):
    sensors = ROOT / 'sensors' / filename
    wrapper = tmp_path / 'model.xml'
    wrapper.write_text(f'<mujoco><include file="{sensors}"/></mujoco>')
    assert scenes.read_world(str(wrapper), ROOT) == (
        wrapper, False, '', '', {'ouster': backend, 'hokuyo': backend})

    xml = ET.parse(sensors)
    for include in xml.iter('include'):
        include.set('file', str(sensors.parent / include.get('file')))
    xml.find('sensor').remove(xml.find("sensor/plugin[@name='hokuyo']"))
    xml.getroot().tag = 'mujoco'
    xml.write(wrapper)
    assert scenes.read_world(str(wrapper), ROOT).lidars == {'ouster': backend}

    xml.find("extension/plugin").set('plugin', 'other_sensor')
    xml.write(wrapper)
    assert not scenes.read_world(str(wrapper), ROOT).lidars


@pytest.mark.parametrize(('gpu', 'headless', 'enabled'), [
    (True, False, True), (True, True, True), (False, False, True), (True, False, False),
], ids=['mixed', 'mixed-headless', 'cpu-only', 'disabled'])
def test_launch_wires_world_lidars_to_bridge_and_filters(tmp_path, monkeypatch, gpu, headless, enabled):
    # The world supplies a CPU Ouster and optionally a GPU Hokuyo.
    model = ET.fromstring('<mujoco><extension/><worldbody/><sensor/></mujoco>')
    sensors = [('ouster', 'mujoco.plugin.lidar', 'os_lidar')]
    if gpu:
        sensors.append(('hokuyo', 'hsky.sensor.gpu_lidar', 'front_hokuyo_link'))
    for name, plugin, frame in sensors:
        driver = ET.SubElement(model.find('extension'), 'plugin', plugin=plugin)
        instance = ET.SubElement(driver, 'instance', name=name)
        ET.SubElement(instance, 'include', file=str(ROOT / 'sensors' / f'{name}_lidar.xml'))
        ET.SubElement(model.find('worldbody'), 'site', name=frame)
        ET.SubElement(model.find('sensor'), 'plugin', name=name, instance=name, objtype='site', objname=frame)
    path = tmp_path / 'model.xml'
    ET.ElementTree(model).write(path)
    monkeypatch.setattr(launch, 'get_package_prefix', lambda _: str(tmp_path))
    setting = '__GLVND_DISALLOW_PATCHING'
    monkeypatch.delenv(setting, raising=False)
    context = LaunchContext()
    context.launch_configurations.update(world=str(path), use_manipulator_control='true',
                                         namespace='/test', use_rviz='false',
                                         headless=str(headless).lower(), use_lidar=str(enabled).lower())
    plugins, filter_flags, bridge_environment = {}, [], []
    for action in platform_actions(context):
        scoped_parameters = dict(context.launch_configurations.get('global_params', []))
        if isinstance(action, Node) and action.node_executable == 'ros2_control_node':
            bridge_environment.append(context.environment.get(setting))
            plugins.update(scoped_parameters)
        else:
            assert setting not in context.environment
            assert not scoped_parameters
        if isinstance(action, IncludeLaunchDescription):
            args = dict(action.launch_arguments)
            filter_flags.append(tuple(perform_substitutions(context, normalize_to_list_of_substitutions(args[name]))
                                      for name in ('use_ouster', 'use_hokuyo')))
    assert setting not in context.environment
    assert bridge_environment == ['1' if gpu and enabled and not headless else None]
    assert filter_flags == ([('true', str(gpu).lower())] if enabled else [])

    expected = {
        'mujoco_plugins.lidars.type': 'mujoco_ros2_control_plugins/Mujoco3dLidarPlugin',
        'mujoco_plugins.lidars.ouster.frame_name': 'os_lidar',
        'mujoco_plugins.lidars.ouster.topic': '/test/sensors/lidar/ouster/points_raw',
    }
    if gpu:
        expected.update({
            'mujoco_plugins.gpu_lidars.type': 'hsky_mujoco/GpuLidarPublisher',
            'mujoco_plugins.gpu_lidars.hokuyo.frame_name': 'front_hokuyo_link',
            'mujoco_plugins.gpu_lidars.hokuyo.topic': '/test/sensors/lidar/hokuyo/scan_raw',
            'mujoco_plugins.gpu_lidars.hokuyo.noise_stddev': 0.01,
            'mujoco_plugins.gpu_lidars.hokuyo.noise_seed': 0,
        })
    assert plugins == (expected if enabled else {})


@pytest.mark.parametrize(('sigma', 'seed'), [('0.01', '0'), ('0.0', '4294967295'), ('0.025', '19')])
def test_lidar_noise_validation(sigma, seed):
    assert scenes.parse_lidar_noise({'lidar_noise_stddev': sigma, 'lidar_noise_seed': seed}) == (
        float(sigma), int(seed))


@pytest.mark.parametrize(('key', 'value'), [
    ('lidar_noise_stddev', '-0.01'), ('lidar_noise_stddev', 'nan'),
    ('lidar_noise_stddev', 'inf'), ('lidar_noise_stddev', 'bad'),
    ('lidar_noise_seed', '-1'), ('lidar_noise_seed', '4294967296'),
    ('lidar_noise_seed', '1.5'), ('lidar_noise_seed', 'nan'),
])
def test_invalid_lidar_noise(key, value):
    options = {'lidar_noise_stddev': '0.01', 'lidar_noise_seed': '0'}
    options[key] = value
    with pytest.raises(ValueError, match=key):
        scenes.parse_lidar_noise(options)


def test_builtin_lidar_unique_angles():
    configs = {item.attrib['key']: item.attrib['value']
               for item in ET.parse(ROOT / 'sensors/ouster_lidar.xml').getroot().findall('config')}
    width, height = map(int, configs['resolution'].split())
    lo, hi = map(float, configs['azimuth_range'].split())
    assert (width, height) == (1024, 32)
    assert lo == pytest.approx(-math.pi)
    assert (hi - lo) / (width - 1) == pytest.approx(2 * math.pi / width, abs=1e-14)
    assert math.pi - hi == pytest.approx(2 * math.pi / width, abs=1e-14)
    for driver in scenes.LIDAR_BACKENDS.values():
        root = ET.parse(ROOT / 'sensors' / driver.sensor_file).getroot()
        assert root.find(".//instance[@name='ouster_lidar']/include").get('file') == 'ouster_lidar.xml'


@pytest.mark.parametrize(('backend', 'sigma', 'seed'), [
    ('gpu', None, None), ('cpu', None, None), ('gpu', '0.0', '21'), ('cpu', '0.025', '42'),
])
def test_builtin_lidars_use_shared_noise_publisher(tmp_path, monkeypatch, backend, sigma, seed):
    monkeypatch.setattr(launch, 'get_package_prefix', lambda _: str(tmp_path))
    monkeypatch.setattr(launch, 'compose_scene', lambda *args: (tmp_path / 'model.xml', None))
    context = LaunchContext()
    context.launch_configurations.update(world='ground', namespace='/test', use_rviz='false',
                                         use_twist_mux='false', headless='true', lidar_backend=backend)
    if sigma is not None:
        context.launch_configurations.update(lidar_noise_stddev=sigma, lidar_noise_seed=seed)
    params = {}
    for action in platform_actions(context):
        scoped = dict(context.launch_configurations.get('global_params', []))
        if isinstance(action, Node) and action.node_executable == 'ros2_control_node':
            params.update(scoped)
        else:
            assert not scoped
    prefix = 'mujoco_plugins.' + scenes.LIDAR_BACKENDS[backend].ros_instance
    expected = {prefix + '.type': 'hsky_mujoco/' + backend.capitalize() + 'LidarPublisher'}
    for name, (frame, topic) in scenes.LIDAR_TOPICS.items():
        expected.update({f'{prefix}.{name}.frame_name': frame,
                         f'{prefix}.{name}.topic': '/test/' + topic,
                         f'{prefix}.{name}.noise_stddev': float(sigma) if sigma is not None else 0.01,
                         f'{prefix}.{name}.noise_seed': int(seed) if seed is not None else 0})
    assert params == expected


@pytest.mark.parametrize('name', ['x', 'y', 'z', 'yaw'])
@pytest.mark.parametrize('value', ['nan', 'inf', '-inf', 'bad'])
def test_nonfinite_spawn_rejected(name, value):
    args = dict(zip(('x', 'y', 'z', 'yaw'), scenes.DEFAULT_SPAWN))
    args[name] = value
    with pytest.raises(ValueError, match=name):
        scenes.parse_spawn(args)


@pytest.mark.parametrize('suffix', ['.xml', '.mjb'])
def test_standalone_spawn_override_rejected(tmp_path, monkeypatch, suffix):
    standalone = tmp_path / ('scene' + suffix)
    standalone.write_text('<mujoco/>')
    context = LaunchContext()
    context.launch_configurations.update(world=str(standalone), x='2.0')
    monkeypatch.setattr(launch, 'get_package_prefix', lambda _: str(tmp_path))
    with pytest.raises(ValueError, match='standalone MJCF/MJB'):
        list(platform_actions(context))


def test_fragment_spawn_forwarded(tmp_path, monkeypatch):
    monkeypatch.setattr(launch, 'get_package_prefix', lambda _: str(tmp_path))
    calls = []
    def compose(*args):
        calls.append(args)
        return tmp_path / 'model.xml', None
    monkeypatch.setattr(launch, 'compose_scene', compose)
    context = LaunchContext()
    context.launch_configurations.update(x='2.0', y='-1.0', z='0.5', yaw='1.57',
                                         use_rviz='false', use_lidar='false', use_twist_mux='false')
    list(platform_actions(context))
    assert calls[0][-1] == (2., -1., 0.5, 1.57)


def test_robot_cache_keys_and_atomic_publication(tmp_path, monkeypatch):
    monkeypatch.setenv('XDG_CACHE_HOME', str(tmp_path / 'cache'))
    monkeypatch.setattr(scenes, 'get_package_prefix', lambda _: str(tmp_path))
    generator = tmp_path / 'lib/hsky_mujoco/generate_scene'
    monkeypatch.setattr(scenes, 'get_package_share_directory', lambda _: str(tmp_path))
    tire_contact = tmp_path / 'config/tire_contact.xml'
    tire_contact.parent.mkdir(parents=True)
    tire_contact.write_text('<mujoco><default><geom friction="0.7 0.02 0.001"/></default></mujoco>')
    generator.parent.mkdir(parents=True)
    generator.write_text('generator 1')
    mesh = tmp_path / 'husky.stl'
    mesh.write_bytes(b'geometry 1')
    description = """<robot name="husky"><link name="base"><visual><geometry>
        <mesh filename="husky.stl"/></geometry></visual></link></robot>"""

    calls = []

    def generate(command, *, check):
        calls.append(command)
        assert check
        assert ET.parse(command[1]).find('.//mesh').get('filename') == str(mesh)
        Path(command[2]).write_text('<mujoco/>')

    monkeypatch.setattr(scenes.subprocess, 'run', generate)

    def compose(world, profile='', sensors_file=None, spawn=scenes.DEFAULT_SPAWN):
        scene, temporary = scenes.compose_scene(ET.fromstring(description), tmp_path, world, profile, sensors_file, spawn)
        assert temporary is None
        return scene

    ground = ROOT / 'worlds/ground.xml'
    with ThreadPoolExecutor(max_workers=2) as pool:
        first, second = pool.map(compose, [ground, ground])
    assert first == second and len(calls) == 1
    def included_robot(scene):
        return Path(ET.parse(scene).find('include').get('file'))

    robot = included_robot(first)
    assert robot.name == 'robot.xml' and robot.is_file()
    assert robot.parent != first.parent
    assert ET.parse(first).findall('include')[1].get('file') == str(ground)

    sensors = ROOT / 'sensors/lidars.xml'
    with_sensors = compose(ground, sensors_file=sensors)
    assert with_sensors != first and included_robot(with_sensors) == robot
    assert scenes.read_world(str(with_sensors), ROOT).lidars == {'ouster': 'cpu', 'hokuyo': 'cpu'}
    assert scenes.read_world(str(first), ROOT).lidars == {}
    assert len(calls) == 1

    another = tmp_path / 'other.xml'
    another.touch()
    assert included_robot(compose(another)) == robot
    assert len(calls) == 1
    assert included_robot(compose(another, 'precise')) != robot
    assert calls[-1][-1] == '--precise-arm'
    pose = (2.0, -1.0, 0.5, 1.57)
    shifted = compose(ground, spawn=pose)
    assert included_robot(shifted) != robot
    assert calls[-1][3:] == ['--spawn', '2.0', '-1.0', '0.5', '1.57']
    count = len(calls)
    assert compose(ground, spawn=pose) == shifted
    assert compose(ground) == first
    assert len(calls) == count
    for index in range(4):
        changed = list(pose)
        changed[index] += 0.1
        assert compose(ground, spawn=tuple(changed)) != shifted

    mesh.write_bytes(b'geometry 2')
    edited = compose(ground)
    assert included_robot(edited) != robot
    generator.write_text('generator 2')
    rebuilt = included_robot(compose(ground))
    assert rebuilt != included_robot(edited)

    tire_contact.write_text('<mujoco><default><geom friction="0.4 0.02 0.001"/></default></mujoco>')
    assert included_robot(compose(ground)) != rebuilt

    mesh.write_bytes(b'geometry 3')
    def fail_after_writing(command, *, check):
        Path(command[2]).write_text('partial')
        raise RuntimeError('interrupted conversion')

    monkeypatch.setattr(scenes.subprocess, 'run', fail_after_writing)
    with pytest.raises(RuntimeError, match='interrupted conversion'):
        compose(ground)
    monkeypatch.setattr(scenes.subprocess, 'run', generate)
    assert ET.parse(included_robot(compose(ground))).getroot().tag == 'mujoco'


def spawner_cli_arguments(context, spawner):
    """Expand only the application arguments, not deferred ROS node arguments."""
    args = []
    for substitutions in spawner.cmd:
        arg = perform_substitutions(context, substitutions)
        if arg == '--ros-args':
            break
        args.append(arg)
    return args


@pytest.mark.parametrize(('mode', 'input_topic', 'tf_enabled'), [
    ('ground_truth', 'simulator/floating_base_state', False),
    ('wheel', 'platform/odom', True),
])
@pytest.mark.parametrize('namespace', ['robot_a', 'robot_b'])
def test_odometry_modes(tmp_path, monkeypatch, mode, input_topic, tf_enabled, namespace):
    standalone = tmp_path / 'scene.xml'
    standalone.write_text('<mujoco/>')
    context = LaunchContext()
    context.launch_configurations.update(world=str(standalone), use_manipulator_control='true',
                                        namespace=namespace, ros_namespace='/fleet',
                                        use_rviz='false', use_lidar='false', use_twist_mux='false',
                                        odom_mode=mode, local_odom_topic='custom/odom')
    monkeypatch.setattr(launch, 'get_package_prefix', lambda _: str(tmp_path))
    nodes = {a.node_executable: a for a in platform_actions(context) if isinstance(a, Node)}
    manager = nodes['ros2_control_node']
    adapter = nodes['gt_odom_to_tf']
    for node in (manager, adapter, nodes['spawner']):
        node._perform_substitutions(context)
        assert node.expanded_node_namespace == '/fleet/' + namespace
    assert dict(manager.expanded_remapping_rules)['/simulator/floating_base_state'] == 'simulator/floating_base_state'
    assert dict(manager.expanded_remapping_rules)['~/odom'] == 'platform/odom'
    assert dict(adapter.expanded_remapping_rules) == {
        'input_odom': input_topic, 'output_odom': 'custom/odom', '/tf': 'tf', '/tf_static': 'tf_static'}
    params, = evaluate_parameters(context, adapter._Node__parameters)
    assert params == {'use_sim_time': True, 'odom_mode': mode}
    # Node.execute() supplies the ROS-specific locals; this test does not run it.
    args = spawner_cli_arguments(context, nodes['spawner'])
    override = Path(next(arg for arg in args if 'controller_overrides' in arg))
    control = yaml.safe_load(override.read_text())['/**/platform_velocity_controller']['ros__parameters']
    assert control['enable_odom_tf'] is tf_enabled
    assert not control['tf_frame_prefix_enable']


@pytest.mark.parametrize('profile', ['physical', 'lightweight'])
@pytest.mark.parametrize('enabled', [True, False])
def test_model_profile_and_frozen_controller_contract(tmp_path, monkeypatch, profile, enabled):
    context = LaunchContext()
    context.launch_configurations.update(world='ground', use_rviz='false', use_lidar='false',
        inertial_profile=profile, use_manipulator_control=str(enabled).lower())
    monkeypatch.setattr(launch, 'get_package_prefix', lambda _: str(tmp_path))
    captured = []
    def compose(robot, *args):
        captured.append(ET.fromstring(ET.tostring(robot)))
        return tmp_path / 'robot.xml', None
    monkeypatch.setattr(launch, 'compose_scene', compose)
    nodes = {a.node_executable: a for a in platform_actions(context) if isinstance(a, Node)}
    robot, = captured
    assert float(robot.find("link[@name='arm_link_base']/inertial/mass").get('value')) == pytest.approx(
        2.7 if profile == 'physical' else .00027)
    assert robot.find("joint[@name='arm_joint2']").get('type') == ('revolute' if enabled else 'fixed')
    cmd = spawner_cli_arguments(context, nodes['spawner'])
    assert ('arm_traj_controller' in cmd) == enabled
    assert ('gripper_controller' in cmd) == enabled
    assert 'joint_state_broadcaster' in cmd and 'platform_velocity_controller' in cmd
    rsp = nodes['robot_state_publisher']
    rsp._perform_substitutions(context)
    params, = evaluate_parameters(context, rsp._Node__parameters)
    assert ET.tostring(ET.fromstring(params['robot_description'])) == ET.tostring(robot)


@pytest.mark.parametrize('world', ['tabletop', 'cafe_pick_place', 'standalone.xml', 'standalone.mjb'])
def test_frozen_rejects_pick_and_standalone(tmp_path, monkeypatch, world):
    if world.startswith('standalone'):
        path = tmp_path / world
        path.write_text('<mujoco/>')
        world = str(path)
    context = LaunchContext()
    context.launch_configurations.update(world=world, use_manipulator_control='false')
    monkeypatch.setattr(launch, 'get_package_prefix', lambda _: str(tmp_path))
    with pytest.raises(ValueError, match='Frozen manipulator requires'):
        list(platform_actions(context))


def test_frozen_pose_and_profile_participate_in_robot_cache_key(tmp_path):
    import xacro
    from ament_index_python.packages import get_package_share_path
    from hsky_common.freeze_manipulator import freeze_manipulator, load_frozen_pose
    description = get_package_share_path('hsky_description')
    pose = load_frozen_pose(description / 'config/manipulator/frozen_pose.yaml')
    generator = tmp_path / 'generate_scene'
    generator.write_text('cache-key-test')
    def key(profile, positions):
        robot = ET.fromstring(xacro.process_file(str(description / 'urdf/hsky_unified.urdf.xacro'),
            mappings={'backend': 'mujoco', 'use_control': 'true', 'use_manipulator_control': 'false',
                      'inertial_profile': profile}).toxml())
        freeze_manipulator(robot, positions)
        return scenes._robot_inputs(robot, description / 'urdf', generator, '', scenes.DEFAULT_SPAWN)[1]
    baseline = key('physical', pose)
    assert key('physical', pose) == baseline
    assert key('physical', dict(pose, arm_joint1=.3)) != baseline
    assert key('lightweight', pose) != baseline


def test_arm_free_launch(tmp_path, monkeypatch):
    context = LaunchContext()
    # Deliberately leave arm control and wrist camera requested: absence wins.
    context.launch_configurations.update(world='ground', use_rviz='false', headless='true',
        use_manipulator='false', use_manipulator_control='true', use_wrist_camera='true',
        frozen_pose_file=str(tmp_path / 'unused.yaml'))
    monkeypatch.setattr(launch, 'get_package_prefix', lambda _: str(tmp_path))
    captured = []
    def compose(robot, *args):
        captured.append(ET.fromstring(ET.tostring(robot)))
        return tmp_path / 'robot.xml', None
    monkeypatch.setattr(launch, 'compose_scene', compose)
    startup = list(platform_actions(context))
    nodes = {a.node_executable: a for a in startup if isinstance(a, Node)}
    robot, = captured
    assert robot.find("link[@name='arm_link_base']") is None
    assert robot.find("link[@name='wrist_camera_sensor_link']") is None
    assert len(robot.findall('ros2_control/joint')) == 4
    cmd = spawner_cli_arguments(context, nodes['spawner'])
    assert 'joint_state_broadcaster' in cmd and 'platform_velocity_controller' in cmd
    assert 'arm_traj_controller' not in cmd and 'gripper_controller' not in cmd
    rsp = nodes['robot_state_publisher']
    rsp._perform_substitutions(context)
    params, = evaluate_parameters(context, rsp._Node__parameters)
    assert ET.tostring(ET.fromstring(params['robot_description'])) == ET.tostring(robot)
    filters, = [a for a in startup if isinstance(a, IncludeLaunchDescription)]
    preset = perform_substitutions(context, normalize_to_list_of_substitutions(
        dict(filters.launch_arguments)['ouster_self_filter_config']))
    assert preset.endswith('ouster_sim_base_only.yaml')


@pytest.mark.parametrize('world', ['tabletop', 'cafe_pick_place', 'standalone.xml', 'standalone.mjb'])
def test_arm_free_rejects_pick_and_standalone(tmp_path, monkeypatch, world):
    if world.startswith('standalone'):
        path = tmp_path / world
        path.write_text('<mujoco/>')
        world = str(path)
    context = LaunchContext()
    context.launch_configurations.update(world=world, use_manipulator='false')
    monkeypatch.setattr(launch, 'get_package_prefix', lambda _: str(tmp_path))
    with pytest.raises(ValueError, match='Arm-free model requires'):
        list(platform_actions(context))

def test_manipulator_inertial_override_reaches_generated_model(tmp_path, monkeypatch):
    context = LaunchContext()
    context.launch_configurations.update(world='ground', use_rviz='false', use_lidar='false',
        inertial_profile='physical', manipulator_inertial_profile='lightweight',
        use_manipulator_control='false')
    monkeypatch.setattr(launch, 'get_package_prefix', lambda _: str(tmp_path))
    captured = []
    def compose(robot, *args):
        captured.append(ET.fromstring(ET.tostring(robot)))
        return tmp_path / 'robot.xml', None
    monkeypatch.setattr(launch, 'compose_scene', compose)
    list(platform_actions(context))
    robot, = captured
    for name, value in [('arm_link_base', .00027), ('wrist_camera_sensor_link', .0000116),
                        ('top_frame_link', 3.0)]:
        assert float(robot.find(f"link[@name='{name}']/inertial/mass").get('value')) == pytest.approx(value)
    assert robot.find("joint[@name='arm_joint2']").get('type') == 'fixed'


def test_manipulator_override_rejects_standalone(tmp_path, monkeypatch):
    world = tmp_path / 'scene.xml'
    world.write_text('<mujoco/>')
    context = LaunchContext()
    context.launch_configurations.update(world=str(world), manipulator_inertial_profile='lightweight')
    monkeypatch.setattr(launch, 'get_package_prefix', lambda _: str(tmp_path))
    with pytest.raises(ValueError, match='override requires a generated robot'):
        list(platform_actions(context))
