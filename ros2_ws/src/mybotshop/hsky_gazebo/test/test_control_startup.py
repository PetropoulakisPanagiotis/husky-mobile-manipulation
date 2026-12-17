"""Verify Gazebo bringup conditions without starting a simulator."""

from contextlib import suppress
import os
from pathlib import Path
import runpy
import signal
import subprocess
import xml.etree.ElementTree as ET

import pytest
import yaml
from ament_index_python.packages import get_package_share_path
from launch import LaunchContext
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, OpaqueFunction,
    RegisterEventHandler, SetLaunchConfiguration, TimerAction,
)
from launch.events.process import ProcessExited
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters


LAUNCH = Path(__file__).resolve().parents[1] / 'launch/fortress_united.launch.py'


def test_navigation_profile_defaults():
    profile = yaml.safe_load((LAUNCH.parents[1] / 'config/profiles/default_sim.yaml').read_text())
    assert profile['inertial_profile'] == 'lightweight'
    assert profile['manipulator_inertial_profile'] == 'inherit'
    assert profile['use_manipulator'] is True
    assert profile['use_manipulator_control'] is False
    assert profile['top_accessory'] == 'basket_lid'
    assert profile['use_wheel_slip'] is False


def test_fortress_imports_yellow_upper_chassis(tmp_path):
    model = get_package_share_path('hsky_description') / 'urdf/hsky_unified.urdf.xacro'
    urdf = tmp_path / 'robot.urdf'
    urdf.write_bytes(subprocess.check_output(['xacro', str(model), 'backend:=gazebo']))
    sdf = ET.fromstring(subprocess.check_output(['ign', 'sdf', '-p', str(urdf)]))
    [visual] = [v for v in sdf.findall('.//visual')
                if v.findtext('geometry/mesh/uri', '').endswith('/top_chassis.stl')]
    red, green, blue, alpha = map(float, visual.findtext('material/diffuse').split())
    assert red == green and red >= 0.8
    assert blue == 0 and alpha == 1


@pytest.mark.parametrize('control_enabled,arm_enabled,mux_enabled,pose,count,wrist_camera', [
    (True, True, True, 'none', 0, True),
    (True, True, True, 'home', 1, False),
    (True, True, True, 'slam', 1, True),
    (False, True, True, 'slam', 0, True),
    (True, False, False, 'none', 0, False),
])
def test_control_follows_successful_robot_spawn(
        control_enabled, arm_enabled, mux_enabled, pose, count, wrist_camera):
    context = LaunchContext()
    context.launch_configurations.update(
        use_control=str(control_enabled).lower(),
        use_manipulator_control=str(arm_enabled).lower(),
        use_twist_mux=str(mux_enabled).lower(),
        use_wrist_camera=str(wrist_camera).lower(),
        initial_pose=pose,
    )
    actions = runpy.run_path(str(LAUNCH))['generate_launch_description']().entities
    for action in actions:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    spawn, = [action for action in actions
              if isinstance(action, Node) and action.node_executable == 'create']
    event_args = dict(action=spawn, name='create', cmd=['create'], cwd=None, env=None, pid=1)
    success = ProcessExited(**event_args, returncode=0)
    registrations = [entry for action in actions[:actions.index(spawn)] if isinstance(action, OpaqueFunction)
                     for entry in action.execute(context) or () if isinstance(entry, RegisterEventHandler)]
    registration, = [reg for reg in registrations if reg.event_handler.matches(success)]
    # Simulate a parent's scope restoration before the child's spawn event.
    context.launch_configurations.clear()
    with pytest.raises(RuntimeError, match='Gazebo robot spawn failed'):
        registration.event_handler.handle(ProcessExited(**event_args, returncode=1), context)

    startup = registration.event_handler.handle(success, context)
    spawners = [action for action in startup if isinstance(action, Node) and action.node_executable == 'spawner']
    names = ['joint_state_broadcaster', 'platform_velocity_controller'] if control_enabled else []
    if control_enabled and arm_enabled:
        names.extend(['arm_traj_controller', 'gripper_controller'])
    assert len(spawners) == len(names)
    for spawner, controller in zip(spawners, names):
        assert [perform_substitutions(context, arg) for arg in spawner.cmd[1:4]] == [
            '--controller-manager-timeout', '120', controller,
        ]
    assert sum(isinstance(a, Node) and a.node_executable == 'twist_mux' for a in startup) == mux_enabled
    initializers = [node for timer in startup if isinstance(timer, TimerAction) for node in timer.actions]
    assert sum(node.node_executable == 'manipulator_initial_pose' for node in initializers) == count
    grippers = [node for node in initializers if node.node_executable == 'gripper_init']
    assert len(grippers) == (control_enabled and arm_enabled)
    if grippers:
        params, = evaluate_parameters(context, grippers[0]._Node__parameters)
        assert params.get('position', 0.68) == (0.30 if wrist_camera else 0.68)


@pytest.mark.parametrize('control,arm,source,frozen_enabled', [
    ('true', 'true', 'auto', False),
    ('true', 'false', 'auto', False),
    ('false', 'true', 'auto', True),
    ('false', 'false', 'auto', False),
    ('false', 'true', 'external', False),
    ('true', 'false', 'external', False),
    ('true', 'true', 'external', None),
])
def test_arm_has_one_joint_state_source(control, arm, source, frozen_enabled):
    context = LaunchContext()
    context.launch_configurations.update(
        use_control=control, use_manipulator_control=arm, arm_joint_state_source=source)
    actions = runpy.run_path(str(LAUNCH))['generate_launch_description']().entities
    for action in actions:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    check = next(action for action in actions if isinstance(action, OpaqueFunction))
    if frozen_enabled is None:
        with pytest.raises(RuntimeError, match='requires local Arm Control to be disabled'):
            check.execute(context)
        return
    check.execute(context)
    frozen, = [
        action for action in actions
        if isinstance(action, IncludeLaunchDescription) and
        'joint_states_topic' in dict(action.launch_arguments)
    ]
    frozen.launch_description_source.get_launch_description(context)
    assert frozen.launch_description_source.location.endswith('/frozen_manipulator_state.launch.py')
    assert frozen.condition.evaluate(context) is frozen_enabled

    relay, = [a for a in actions if isinstance(a, Node) and a.node_executable == 'gripper_joint_states_for_tf']
    rsp, = [a for a in actions if isinstance(a, Node) and a.node_executable == 'robot_state_publisher']
    measured = control == 'true' and arm == 'true'
    assert relay.condition.evaluate(context) == measured
    remaps = {perform_substitutions(context, src): perform_substitutions(context, dst)
              for src, dst in rsp._Node__remappings}
    assert remaps['joint_states'] == ('platform/rsp_joint_states' if measured else 'platform/joint_states')
    freq, = evaluate_parameters(context, [rsp._Node__parameters[-1]])
    assert freq['publish_frequency'] == (150.0 if measured else 20.0)


@pytest.mark.parametrize('world', ['test world.sdf', 'narrow_corridor'])
@pytest.mark.parametrize('headless,auto_start', [(True, True), (False, False)])
def test_gazebo_supervisor_starts_the_requested_mode(headless, auto_start, world):
    context = LaunchContext()
    context.launch_configurations.update(
        headless=str(headless).lower(), auto_start=str(auto_start).lower(),
        world=world, render_engine='ogre', use_rviz='false',
    )
    actions = runpy.run_path(str(LAUNCH))['generate_launch_description']().entities
    for action in actions:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    processes = [
        entry for action in actions if isinstance(action, OpaqueFunction)
        for entry in action.execute(context) or () if isinstance(entry, ExecuteProcess)
    ]
    [gazebo] = processes
    command = [perform_substitutions(context, argument) for argument in gazebo.cmd]
    expected = (str(get_package_share_path('hsky_worlds') / 'gazebo/worlds/narrow_corridor.sdf')
                if world == 'narrow_corridor' else world)
    assert command[1:3] == ['gazebo', expected]
    assert Path(command[0]).name == 'ign'
    assert ('-s' in command) is headless
    assert ('-r' in command) is auto_start
    assert command[command.index('--render-engine') + 1] == 'ogre'
    assert command[command.index('--gui-config') + 1].endswith('/config/simulation/gui.config')
    assert command[command.index('--force-version') + 1] == '6'
    assert not gazebo.shell


@pytest.mark.parametrize('mode', ['ekf', 'ground_truth'])
def test_local_odometry_selects_one_source(mode, tmp_path):
    context = LaunchContext()
    context.launch_configurations['odom_mode'] = mode
    if mode == 'ground_truth':
        context.launch_configurations['local_ekf_config'] = str(tmp_path / 'unused.yaml')

    actions = runpy.run_path(str(LAUNCH))['generate_launch_description']().entities
    for action in actions:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    next(action for action in actions if isinstance(action, OpaqueFunction)).execute(context)

    [ekf] = [action for action in actions
             if isinstance(action, Node) and action.node_executable == 'ekf_node']
    assert ekf.node_package == 'robot_localization'
    [preflight] = [action for action in actions if isinstance(action, SetLaunchConfiguration)
                   and perform_substitutions(context, action.name) == 'local_ekf_config']
    assert actions.index(preflight) < actions.index(ekf)
    for action in (ekf, preflight):
        assert action.condition.evaluate(context) is (mode == 'ekf')

    bridges = [
        action for action in actions
        if isinstance(action, Node) and action.node_executable == 'parameter_bridge'
        and any(topic in perform_substitutions(context, action.cmd[1])
                for topic in ('/platform/perfect_odom@', '/robot/tf@'))
    ]
    assert len(bridges) == 2
    assert all(bridge.condition.evaluate(context) is (mode == 'ground_truth')
               for bridge in bridges)
    if mode == 'ekf':
        preflight.execute(context)
        config = Path(context.launch_configurations['local_ekf_config'])
        assert config.parts[-4:] == ('hsky_gazebo', 'config', 'localization',
                                     'ekf_local_odom.yaml')
        assert config.is_file()


@pytest.mark.parametrize('argument', [
    'description_file', 'controllers_config', 'ouster_self_filter_config', 'local_ekf_config',
    'twist_mux_config', 'use_bucket_camera', 'namespace',
])
def test_invalid_inputs_fail_before_starting_gazebo(tmp_path, argument):
    if argument == 'use_bucket_camera':
        value, error = 'false', 'Unknown camera switch use_bucket_camera'
    elif argument == 'namespace':
        value, error = 'fleet//robot', 'Invalid robot namespace'
    else:
        value = error = str(tmp_path / 'missing')
    with subprocess.Popen(
        ['ros2', 'launch', str(LAUNCH), 'headless:=true', 'use_rviz:=false',
         'odom_mode:=ekf', f'{argument}:={value}'],
        text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True,
    ) as process:
        try:
            output, _ = process.communicate(timeout=18)
        finally:
            with suppress(ProcessLookupError):
                os.killpg(process.pid, signal.SIGKILL)
    assert process.returncode == 1
    assert error in output
    assert 'process started' not in output


@pytest.mark.parametrize('parent,child,expected', [
    ('/fleet', '/robot/', 'fleet/robot'),
    ('/fleet', '/', 'fleet'),
    ('', '/', ''),
])
def test_gazebo_model_and_ros_control_use_the_same_namespace(parent, child, expected):
    context = LaunchContext()
    context.launch_configurations.update(ros_namespace=parent, namespace=child)
    actions = runpy.run_path(str(LAUNCH))['generate_launch_description']().entities
    for action in actions:
        action.visit(context)
        if 'platform_robot_description' in context.launch_configurations:
            break
    model = ET.fromstring(context.launch_configurations['platform_robot_description'])
    plugin = model.find("gazebo/plugin[@filename='libign_ros2_control-system.so']/ros")
    assert plugin.findtext('namespace') == expected

    spawn, = [node for node in actions if isinstance(node, Node) and node.node_executable == 'create']
    cmd = [perform_substitutions(context, arg) for arg in spawn.cmd[1:]]
    assert cmd[cmd.index('-name') + 1] == os.path.join(expected, 'robot')
    assert cmd[cmd.index('-topic') + 1] == os.path.join('/', expected, 'robot_description')


@pytest.mark.parametrize('show_view,init_gripper,namespace,parent,expected_ns', [
    (True, True, '/husky', '', '/husky'),
    (True, True, 'robot', '/fleet', '/fleet/robot'),
    (True, True, '/robot/', '/fleet', '/fleet/robot'),
    (True, False, 'robot', '/fleet', '/fleet/robot'),
    (False, True, '/husky', '', '/husky'),
])
def test_platform_view_timing_and_sensor_display(
        show_view, init_gripper, namespace, parent, expected_ns):
    context = LaunchContext()
    context.launch_configurations.update(
        use_rviz=str(show_view).lower(), initialize_gripper=str(init_gripper).lower(),
        ros_namespace=parent, namespace=namespace, top_accessory='basket',
        use_manipulator_control='true')
    actions = runpy.run_path(str(LAUNCH))['generate_launch_description']().entities
    for action in actions:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)

    platform_actions = list(actions)
    for action in platform_actions:
        if isinstance(action, GroupAction):
            platform_actions.extend(action.get_sub_entities())
        elif isinstance(action, IncludeLaunchDescription):
            source = action.launch_description_source
            source.get_launch_description(context)
            assert Path(source.location).name != 'move_group.launch.py'
        elif isinstance(action, Node):
            assert action.node_executable != 'move_group'

    spawn, = [node for node in actions if isinstance(node, Node) and node.node_executable == 'create']
    before_spawn = [entry for action in actions[:actions.index(spawn)] if isinstance(action, OpaqueFunction)
                    for entry in action.execute(context) or ()]
    viewers = [node for node in [*actions, *before_spawn]
               if isinstance(node, Node) and node.node_executable == 'rviz2']
    assert len(viewers) == int(show_view and not init_gripper)
    context.launch_configurations.clear()  # The enclosing launch may have already left its scope.

    def after_exit(registrations, process):
        event = ProcessExited(action=process, name=process.node_executable, cmd=[process.node_executable],
                              cwd=None, env=None, pid=1, returncode=0)
        return [entry for reg in registrations if isinstance(reg, RegisterEventHandler)
                and reg.event_handler.matches(event) for entry in reg.event_handler.handle(event, context)]

    startup = after_exit(before_spawn, spawn)
    assert not any(isinstance(node, Node) and node.node_executable == 'rviz2' for node in startup)
    grippers = [node for timer in startup if isinstance(timer, TimerAction) for node in timer.actions
                if node.node_executable == 'gripper_init']
    assert len(grippers) == int(init_gripper)
    if init_gripper:
        viewers = after_exit(startup, grippers[0])
    if not show_view:
        assert viewers == []
        return
    viewer, = viewers
    assert viewer.node_executable == 'rviz2'
    viewer._perform_substitutions(context)
    assert viewer.expanded_node_namespace == expected_ns
    params, = evaluate_parameters(context, viewer._Node__parameters)
    view = Path(perform_substitutions(context, viewer.cmd[2]))
    assert params == {
        'use_sim_time': True, 'namespace': expected_ns, 'config': str(view),
    }
    manager = yaml.safe_load(view.read_text())['Visualization Manager']
    displays = manager['Displays']
    assert not any(d['Class'].startswith('moveit_rviz_plugin/') for d in displays)
    assert manager['Tools'][0]['Class'] == 'rviz_default_plugins/Interact'
    assert {'Ouster URDF Self Filter', 'Hokuyo Static Self Filter', 'lidar_obstacles'} <= {
        display['Name'] for display in displays}


@pytest.mark.parametrize('control,arm,override,expected', [
    ('true', 'true', None, 'default.yaml'),
    ('true', 'false', None, 'default_rigid.yaml'),
    ('false', 'true', None, 'default_rigid.yaml'),
    ('false', 'false', None, 'default_rigid.yaml'),
    ('true', 'true', 'rigid.yaml', 'rigid.yaml'),
    ('true', 'false', 'default.yaml', 'default.yaml'),
])
def test_arm_dynamics_in_spawned_urdf(control, arm, override, expected):
    context = LaunchContext()
    context.launch_configurations.update(use_control=control, use_manipulator_control=arm)
    dynamics_dir = Path('urdf/config/xarm6/dynamics')
    if override:
        context.launch_configurations['xarm_dynamics_file'] = f'package://hsky_description/{dynamics_dir}/{override}'

    actions = runpy.run_path(str(LAUNCH))['generate_launch_description']().entities
    for action in actions:
        action.visit(context)
        if 'platform_robot_description' in context.launch_configurations:
            break

    model = ET.fromstring(context.launch_configurations['platform_robot_description'])
    assert model.findall('gazebo')
    platform_plugin = model.findtext("ros2_control[@name='a200_hardware']/hardware/plugin")
    assert platform_plugin == ('ign_ros2_control/IgnitionSystem' if control == 'true' else None)
    profile = yaml.safe_load((get_package_share_path('hsky_description') / dynamics_dir / expected).read_text())
    for i in range(1, 7):
        joint_name = f'arm_joint{i}'
        physical = model.find(f"joint[@name='{joint_name}']/dynamics")
        initial = model.findtext(f"ros2_control/joint[@name='{joint_name}']/"
                                 "state_interface[@name='position']/param[@name='initial_value']")
        values = profile[f'joint{i}']
        if arm == 'false':
            assert model.find(f"joint[@name='{joint_name}']").get('type') == 'fixed'
            assert physical is None and initial is None
            continue
        assert float(physical.attrib['damping']) == values['damping']
        assert float(physical.attrib['friction']) == values['friction']
        if control == 'true' and arm == 'true':
            assert float(initial) == values['initial_value']
        else:
            assert initial is None


@pytest.mark.parametrize('source', ['auto', 'external'])
def test_frozen_urdf_and_external_articulated_mode(source):
    context = LaunchContext()
    context.launch_configurations.update(use_manipulator_control='false', arm_joint_state_source=source)
    actions = runpy.run_path(str(LAUNCH))['generate_launch_description']().entities
    for action in actions:
        action.visit(context)
        if 'platform_robot_description' in context.launch_configurations:
            break
    model = ET.fromstring(context.launch_configurations['platform_robot_description'])
    assert model.find("joint[@name='arm_joint2']").get('type') == ('fixed' if source == 'auto' else 'revolute')
    assert len(model.findall('joint/mimic')) == (0 if source == 'auto' else 5)
    assert not model.findall("ros2_control/joint[@name='arm_joint2']")
    assert model.find("joint[@name='front_left_wheel_joint']").get('type') != 'fixed'


@pytest.mark.parametrize('profile, arm_profile', [('lightweight', 'inherit'), ('physical', 'inherit'),
                                                ('physical', 'lightweight')])
def test_fortress_imports_physical_frozen_model(tmp_path, profile, arm_profile):
    from hsky_common.freeze_manipulator import freeze_manipulator, load_frozen_pose
    from ament_index_python.packages import get_package_prefix
    description = get_package_share_path('hsky_description')
    api = runpy.run_path(str(Path(get_package_prefix('hsky_description')) / 'lib/hsky_description/compute_center_of_mass.py'))
    model = ET.fromstring(subprocess.check_output(['xacro', str(description / 'urdf/hsky_unified.urdf.xacro'),
        'backend:=gazebo', 'use_control:=true', 'use_manipulator_control:=false',
        f'inertial_profile:={profile}', f'manipulator_inertial_profile:={arm_profile}',
        'top_accessory:=basket_lid']))
    frozen_pose = load_frozen_pose(description / 'config/manipulator/frozen_pose.yaml')
    freeze_manipulator(model, frozen_pose)
    urdf = tmp_path / 'frozen.urdf'
    urdf.write_bytes(ET.tostring(model))
    expected = api['calculate'](urdf.read_bytes(), 'base_forward_link', {}, True)
    sdf = ET.fromstring(subprocess.check_output(['ign', 'sdf', '-p', str(urdf)], timeout=30))
    robot = sdf.find('model')
    assert robot is not None
    assert not [j for j in robot.findall('joint') if j.get('name').startswith(('arm_', 'gripper_'))
                and j.get('type') != 'fixed']
    assert len([j for j in robot.findall('joint') if j.get('type') != 'fixed']) == 4
    assert robot.find('.//sensor[@name="wrist_camera"]') is not None
    assert robot.find('.//sensor[@name="basket_camera"]') is not None
    # Fixed-link reduction may rename collisions, but it must not discard them.
    assert len(robot.findall('link/collision')) == len(model.findall('link/collision'))
    masses = [float(m.text) for m in robot.findall('link/inertial/mass')]
    actual_mass = sum(masses)
    print(f'Fortress frozen {profile}: URDF={expected["total_mass_kg"]:.9f} kg, '
          f'SDF={actual_mass:.9f} kg, error={abs(actual_mass-expected["total_mass_kg"]):.9g} kg')
    assert actual_mass == pytest.approx(expected['total_mass_kg'], abs=1e-3)


@pytest.mark.parametrize('overrides, message', [
    ({'initial_pose': 'home'}, 'cannot execute initial_pose'),
    ({'world': 'pick_place.sdf'}, 'incompatible with the pick/place world'),
])
def test_frozen_mode_rejects_manipulation_requests(overrides, message):
    context = LaunchContext()
    context.launch_configurations.update(use_manipulator_control='false', **overrides)
    actions = runpy.run_path(str(LAUNCH))['generate_launch_description']().entities
    for action in actions:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    check = next(a for a in actions if isinstance(a, OpaqueFunction))
    with pytest.raises(RuntimeError, match=message):
        check.execute(context)


def test_arm_free_launch(tmp_path):
    context = LaunchContext()
    context.launch_configurations.update(use_manipulator='false', use_manipulator_control='true',
        use_wrist_camera='true', initialize_gripper='true', world='flat.sdf',
        top_accessory='basket', frozen_pose_file=str(tmp_path / 'unused.yaml'), use_rviz='false')
    actions = runpy.run_path(str(LAUNCH))['generate_launch_description']().entities
    for action in actions:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    spawn, = [a for a in actions if isinstance(a, Node) and a.node_executable == 'create']
    entries = [entry for a in actions[:actions.index(spawn)] if isinstance(a, OpaqueFunction)
               for entry in a.execute(context) or ()]
    args = context.launch_configurations
    assert all(args[name] == 'false' for name in ('use_manipulator_control', 'use_wrist_camera', 'initialize_gripper'))
    assert args['ouster_self_filter_config'].endswith('ouster_sim_base_only.yaml')
    model = ET.fromstring(args['platform_robot_description'])
    assert model.find("link[@name='arm_link_base']") is None
    assert model.find("link[@name='wrist_camera_sensor_link']") is None
    assert len(model.findall('ros2_control/joint')) == 4
    relay, = [a for a in actions if isinstance(a, Node) and a.node_executable == 'gripper_joint_states_for_tf']
    assert not relay.condition.evaluate(context)
    event = ProcessExited(action=spawn, name='create', cmd=['create'], cwd=None, env=None, pid=1, returncode=0)
    startup = [item for a in entries if isinstance(a, RegisterEventHandler) and a.event_handler.matches(event)
               for item in a.event_handler.handle(event, context)]
    names = [perform_substitutions(context, a.cmd[3]) for a in startup
             if isinstance(a, Node) and a.node_executable == 'spawner']
    assert names == ['joint_state_broadcaster', 'platform_velocity_controller']
    assert not any(isinstance(a, TimerAction) for a in startup)
    # Fortress must import the actual reduced model (not merely accept the XML).
    urdf = tmp_path / 'base_only.urdf'
    urdf.write_bytes(ET.tostring(model))
    sdf = ET.fromstring(subprocess.check_output(['ign', 'sdf', '-p', str(urdf)], timeout=30))
    assert not sdf.findall('.//sensor[@name="wrist_camera"]')
    assert sdf.find('.//sensor[@name="basket_camera"]') is not None
    assert len([j for j in sdf.findall('model/joint') if j.get('type') != 'fixed']) == 4


@pytest.mark.parametrize('overrides, message', [
    ({'initial_pose': 'home'}, 'cannot execute initial_pose'),
    ({'arm_joint_state_source': 'external'}, 'external arm JointState'),
    ({'world': 'pick_place.sdf'}, 'incompatible with pick/place'),
    ({'world': 'cafe_pick_place.sdf'}, 'incompatible with pick/place'),
    ({'use_center_of_mass': 'true'}, 'explicit matching center_of_mass_config'),
])
def test_arm_free_rejects_incompatible_requests(overrides, message):
    context = LaunchContext()
    context.launch_configurations.update(use_manipulator='false', **overrides)
    actions = runpy.run_path(str(LAUNCH))['generate_launch_description']().entities
    for action in actions:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    check = next(a for a in actions if isinstance(a, OpaqueFunction))
    with pytest.raises(RuntimeError, match=message):
        check.execute(context)

def test_manipulator_inertial_override_reaches_spawn_description():
    context = LaunchContext()
    context.launch_configurations.update(inertial_profile='physical', use_manipulator_control='false',
        manipulator_inertial_profile='lightweight', use_wrist_camera='true')
    actions = runpy.run_path(str(LAUNCH))['generate_launch_description']().entities
    for action in actions:
        action.visit(context)
        if 'platform_robot_description' in context.launch_configurations:
            break
    robot = ET.fromstring(context.launch_configurations['platform_robot_description'])
    for name, value in [('arm_link_base', .00027), ('wrist_camera_sensor_link', .0000116),
                        ('top_frame_link', 3.0)]:
        assert float(robot.find(f"link[@name='{name}']/inertial/mass").get('value')) == pytest.approx(value)
    assert robot.find("joint[@name='arm_joint2']").get('type') == 'fixed'


def test_manipulator_override_rejects_saved_com():
    context = LaunchContext()
    context.launch_configurations.update(manipulator_inertial_profile='lightweight', use_center_of_mass='true')
    actions = runpy.run_path(str(LAUNCH))['generate_launch_description']().entities
    with pytest.raises(RuntimeError, match='offline custom COM report'):
        for action in actions:
            action.visit(context)

@pytest.mark.parametrize('enabled', ['false', 'true'])
def test_wheel_slip_selection_reaches_spawn_description(enabled):
    context = LaunchContext()
    context.launch_configurations.update(use_wheel_slip=enabled, use_manipulator='false')
    actions = runpy.run_path(str(LAUNCH))['generate_launch_description']().entities
    for action in actions:
        action.visit(context)
        if 'platform_robot_description' in context.launch_configurations:
            break
    robot = ET.fromstring(context.launch_configurations['platform_robot_description'])
    plugins = robot.findall("gazebo/plugin[@name='ignition::gazebo::systems::WheelSlip']")
    assert bool(plugins) == (enabled == 'true')
    if plugins:
        assert len(plugins[0].findall('wheel')) == 4
