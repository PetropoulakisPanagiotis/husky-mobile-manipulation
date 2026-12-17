"""Check that selecting a simulator cannot select the wrong hardware system."""

from pathlib import Path
from unittest.mock import patch
import xml.etree.ElementTree as ET

import pytest
import xacro


ROOT = Path(__file__).resolve().parents[1]
MUJOCO = 'mujoco_ros2_control/MujocoSystemInterface'
IGNITION = 'ign_ros2_control/IgnitionSystem'


@pytest.fixture
def expand():
    def source_share(package):
        assert package == 'hsky_description', f'Model expansion requested external package {package}'
        return str(ROOT)

    def expand_robot(backend=None, entry='hsky_unified', **arguments):
        if backend is not None:
            arguments['backend'] = backend
        return ET.fromstring(xacro.process_file(
            str(ROOT / f'urdf/{entry}.urdf.xacro'),
            mappings={'use_control': 'true', **arguments},
        ).toxml())

    with patch('ament_index_python.packages.get_package_share_directory', side_effect=source_share):
        yield expand_robot


@pytest.mark.parametrize('backend', ['gazebo', 'mujoco'])
@pytest.mark.parametrize('storage_box', ['none', 'basket', 'basket_lid'])
def test_removing_divider_only_changes_its_geometry_and_inertia(expand, backend, storage_box):
    baseline = expand(backend, top_accessory=storage_box)
    undivided = expand(backend, top_accessory=storage_box, front_storage_box_divider='false')
    if storage_box != 'none':
        basket = baseline.find("link[@name='front_storage_box_link']")
        basket.remove(basket.find("visual[@name='front_storage_box_divider']"))
        basket.remove(basket.find("collision[@name='front_storage_box_divider_collision']"))
        reduced = undivided.find("link[@name='front_storage_box_link']")
        assert float(reduced.find('inertial/mass').get('value')) < float(basket.find('inertial/mass').get('value'))
        basket.remove(basket.find('inertial'))
        reduced.remove(reduced.find('inertial'))
    assert ET.tostring(undivided) == ET.tostring(baseline)


def test_invalid_storage_box_is_rejected(expand):
    with pytest.raises(xacro.XacroException, match='top_accessory must be'):
        expand('gazebo', top_accessory='invalid')


@pytest.mark.parametrize('backend', ['gazebo', 'mujoco'])
def test_full_model_uses_packaged_stl_meshes(expand, backend):
    robot = expand(backend, top_accessory='basket_lid')
    prefix = 'package://hsky_description/'
    filenames = {mesh.attrib['filename'] for mesh in robot.findall('.//mesh')}
    assert filenames
    for filename in filenames:
        assert filename.startswith(prefix) and filename.endswith('.stl'), filename
        assert (ROOT / filename[len(prefix):]).is_file(), filename


def test_gazebo_uses_gazebo_interfaces(expand):
    gazebo = expand('gazebo', top_accessory='basket')
    assert gazebo.findall('gazebo/sensor')
    assert [system.findtext('hardware/plugin') for system in gazebo.findall('ros2_control')] == [
        IGNITION, IGNITION, IGNITION,
    ]


@pytest.mark.parametrize('entry', ['hsky_unified', 'hsky_manipulator'])
def test_default_model_is_gazebo(expand, entry):
    default = expand(entry=entry)
    assert ET.tostring(default) == ET.tostring(expand('gazebo', entry=entry))


def test_gazebo_default_uses_bundled_simulator_controllers(expand):
    robot = expand('gazebo', use_manipulator_control='false')
    [system] = robot.findall('ros2_control')
    assert system.findtext('hardware/plugin') == IGNITION
    path = robot.findtext("gazebo/plugin[@name='ign_ros2_control::IgnitionROS2ControlPlugin']/parameters")
    assert Path(path) == ROOT / 'urdf/config/controllers/default_sim.yaml'
    assert Path(path).is_file()


@pytest.mark.parametrize('backend', ['gazebo', 'mujoco'])
def test_control_disabled_omits_all_hardware(expand, backend):
    robot = expand(backend, use_control='false')
    assert not robot.findall('ros2_control')
    assert robot.find("gazebo/plugin[@name='ign_ros2_control::IgnitionROS2ControlPlugin']") is None
    assert bool(robot.findall('gazebo/sensor')) == (backend == 'gazebo')


@pytest.mark.parametrize('arm_enabled', [True, False])
def test_mujoco_uses_one_system_and_the_requested_joints(expand, arm_enabled):
    robot = expand('mujoco', use_manipulator_control=str(arm_enabled).lower())
    assert not robot.findall('gazebo')
    [control] = robot.findall('ros2_control')
    assert control.findtext('hardware/plugin') == MUJOCO
    interfaces = {
        joint.get('name'): [command.get('name') for command in joint.findall('command_interface')]
        for joint in control.findall('joint')
    }
    expected = {
        f'{axle}_{side}_wheel_joint': ['velocity']
        for axle in ('front', 'rear')
        for side in ('left', 'right')
    }
    if arm_enabled:
        expected.update({f'arm_joint{i}': ['position'] for i in range(1, 7)})
        expected['gripper_finger_joint'] = ['position']
    assert interfaces == expected
    assert len(robot.findall("joint/mimic[@joint='gripper_finger_joint']")) == 5
    assert not any(link.get('name').endswith('_mimic') for link in robot.findall('link'))
    assert robot.find("joint[@name='arm_joint3']/dynamics").attrib == {
        'damping': '1.0', 'friction': '0.2',
    }


@pytest.mark.parametrize('backend', ['gazebo', 'mujoco'])
@pytest.mark.parametrize('profile', ['lightweight', 'physical'])
def test_standalone_arm_selects_model_conventions_without_hardware(expand, backend, profile):
    robot = expand(backend, entry='hsky_manipulator', inertial_profile=profile)
    assert not robot.findall('ros2_control')
    assert not robot.findall('gazebo')
    gazebo_frame = robot.find("link[@name='gripper_right_outer_knuckle_mimic']")
    assert (gazebo_frame is not None) == (backend == 'gazebo')
    mass = robot.find("link[@name='arm_link_base']/inertial/mass").get('value')
    assert float(mass) == pytest.approx(2.7 if profile == 'physical' else 0.00027)


@pytest.mark.parametrize('entry', ['hsky_unified', 'hsky_manipulator'])
@pytest.mark.parametrize('backend', ['real', 'unsupported', 'true', 'false'])
def test_invalid_backend_is_rejected(expand, backend, entry):
    with pytest.raises(xacro.XacroException, match='backend must be gazebo or mujoco'):
        expand(backend, entry=entry)


@pytest.mark.parametrize('backend', ['gazebo', 'mujoco'])
@pytest.mark.parametrize('lidar,imu', [('true', 'true'), ('true', 'false'), ('false', 'true')])
def test_ouster_measurement_frames(expand, backend, lidar, imu):
    robot = expand(backend, use_ouster=lidar, use_ouster_imu=imu)
    links = {link.get('name') for link in robot.findall('link')}
    assert {'ouster_link', 'base_imu_link'} <= links
    assert ('os_lidar' in links) == (lidar == 'true')
    assert ('os_imu' in links) == (lidar == imu == 'true')
    if 'os_imu' in links:
        joint = robot.find("joint[@name='ouster_to_os_imu_joint']")
        assert joint.find('parent').get('link') == 'ouster_link'
        xyz = [float(value) for value in joint.find('origin').get('xyz').split()]
        assert xyz == pytest.approx([-0.002441, -0.009725, 0.007533])


@pytest.mark.parametrize('backend', ['gazebo', 'mujoco'])
@pytest.mark.parametrize('profile', ['lightweight', 'physical'])
def test_frozen_manipulator_keeps_geometry_and_com(expand, backend, profile):
    import runpy
    import numpy as np
    from hsky_common.freeze_manipulator import freeze_manipulator, load_frozen_pose
    api = runpy.run_path(str(ROOT / 'scripts/compute_center_of_mass.py'))
    robot = expand(backend, inertial_profile=profile, top_accessory='basket_lid', use_manipulator_control='false')
    pose = load_frozen_pose(ROOT / 'config/manipulator/frozen_pose.yaml')
    original = ET.tostring(robot)
    before = api['calculate'](original, 'base_forward_link', pose, True)
    freeze_manipulator(robot, pose)
    frozen = ET.tostring(robot)
    after = api['calculate'](frozen, 'base_forward_link', {}, True)
    assert before['total_mass_kg'] == after['total_mass_kg']
    assert before['com_xyz_m'] == pytest.approx(after['com_xyz_m'], abs=1e-10)
    for a, b in zip(before['massive_links'], after['massive_links']):
        assert a['link'] == b['link'] and a['mass_kg'] == b['mass_kg']
        assert a['com_xyz_m'] == pytest.approx(b['com_xyz_m'], abs=1e-10)
    # Independent FK using the COM calculator's origin and joint-motion functions.
    def frames(xml, positions):
        root = ET.fromstring(xml)
        poses = {'base_forward_link': np.eye(4)}
        joints = {j.find('child').get('link'): j for j in root.findall('joint')}
        def world(name):
            if name not in poses:
                j = joints[name]
                poses[name] = (world(j.find('parent').get('link')) @ api['transform'](j.find('origin')) @
                               api['joint_motion'](j, positions.get(j.get('name'), 0.)))
            return poses[name]
        return {l.get('name'): world(l.get('name')) for l in root.findall('link')}
    a = frames(original, before['joint_positions_rad_or_m'])
    b = frames(frozen, {})
    for name in a:
        assert a[name] == pytest.approx(b[name], abs=1e-10), name
    assert [ET.tostring(l) for l in ET.fromstring(original).findall('link')] == [ET.tostring(l) for l in robot.findall('link')]
    assert all(j.get('type') == 'fixed' for j in robot.findall('joint') if j.get('name').startswith(('arm_', 'gripper_')))
    assert not robot.findall('joint/mimic')
    assert len([j for j in robot.findall('joint') if j.get('type') != 'fixed']) == 4


@pytest.mark.parametrize('backend, plugin', [('gazebo', IGNITION), ('mujoco', MUJOCO)])
@pytest.mark.parametrize('profile', ['physical', 'lightweight'])
@pytest.mark.parametrize('requested_control', ['true', 'false'])
def test_arm_free_model_preserves_platform(expand, backend, plugin, profile, requested_control):
    import runpy
    settings = dict(inertial_profile=profile, top_accessory='basket', use_wrist_camera='true',
                    use_manipulator_control=requested_control)
    full = expand(backend, **settings)
    robot = expand(backend, use_manipulator='false', **settings)
    explicit = expand(backend, use_manipulator='true', **settings)
    assert ET.tostring(explicit) == ET.tostring(full)
    links = {link.get('name'): link for link in robot.findall('link')}
    assert {'base_forward_link', 'base_body_link', 'arm_mount_link', 'os_lidar',
            'front_hokuyo_link', 'basket_camera_sensor_link'} <= links.keys()
    assert not any(name.startswith(('arm_link', 'arm_flange', 'gripper_', 'wrist_camera'))
                   or name == 'tool0' for name in links)
    full_links = {link.get('name'): link for link in full.findall('link')}
    assert all(ET.tostring(link) == ET.tostring(full_links[name]) for name, link in links.items())
    wheels = {f'{axle}_{side}_wheel_joint' for axle in ('front', 'rear') for side in ('left', 'right')}
    assert {j.get('name') for j in robot.findall('joint') if j.get('type') != 'fixed'} == wheels
    control, = robot.findall('ros2_control')
    assert control.findtext('hardware/plugin') == plugin
    assert {j.get('name') for j in control.findall('joint')} == wheels
    assert all([c.get('name') for c in j.findall('command_interface')] == ['velocity']
               for j in control.findall('joint'))
    assert not robot.findall('joint/mimic')
    assert not robot.findall('.//sensor[@name="wrist_camera"]')
    assert not any(g.get('reference', '').startswith(('arm_link', 'wrist_camera', 'gripper_'))
                   for g in robot.findall('gazebo'))
    api = runpy.run_path(str(ROOT / 'scripts/compute_center_of_mass.py'))
    assert api['inertial_profile_of'](ET.tostring(robot)) == profile
    base_mass = api['calculate'](ET.tostring(robot), 'base_forward_link', {}, True)['total_mass_kg']
    full_mass = api['calculate'](ET.tostring(full), 'base_forward_link', {}, True)['total_mass_kg']
    removed = sum(float(link.find('inertial/mass').get('value'))
                  for name, link in full_links.items() if name not in links
                  and link.find('inertial/mass') is not None)
    assert removed > 0 and base_mass < full_mass
    assert full_mass-base_mass == pytest.approx(removed, abs=1e-9)

@pytest.mark.parametrize('backend', ['gazebo', 'mujoco'])
@pytest.mark.parametrize('global_profile', ['physical', 'lightweight'])
def test_manipulator_inertial_override(expand, backend, global_profile):
    settings = dict(inertial_profile=global_profile, top_accessory='basket_lid',
                    use_wrist_camera='true', use_manipulator_control='false')
    baseline = expand(backend, **settings)
    inherited = expand(backend, manipulator_inertial_profile='inherit', **settings)
    physical = expand(backend, manipulator_inertial_profile='physical', **settings)
    light = expand(backend, manipulator_inertial_profile='lightweight', **settings)
    assert ET.tostring(baseline) == ET.tostring(inherited)
    arm_free = expand(backend, use_manipulator='false', **settings)
    assert ET.tostring(arm_free) == ET.tostring(expand(
        backend, use_manipulator='false', manipulator_inertial_profile='lightweight', **settings))
    platform_links = {link.get('name') for link in arm_free.findall('link')}
    maps = [{link.get('name'): link for link in model.findall('link')}
            for model in (inherited, physical, light)]
    assert maps[0].keys() == maps[1].keys() == maps[2].keys()
    scaled = set()
    for name in maps[0]:
        original, full, reduced = [mapping[name] for mapping in maps]
        if name in platform_links:
            assert ET.tostring(original) == ET.tostring(full) == ET.tostring(reduced), name
            continue
        full_mass = full.find('inertial/mass')
        if full_mass is None:
            assert reduced.find('inertial') is None
            continue
        scaled.add(name)
        assert float(reduced.find('inertial/mass').get('value')) == pytest.approx(
            1e-4 * float(full_mass.get('value')), rel=1e-10, abs=1e-15), name
        assert full.find('inertial/origin').attrib == reduced.find('inertial/origin').attrib, name
        for key, value in full.find('inertial/inertia').attrib.items():
            assert float(reduced.find('inertial/inertia').get(key)) == pytest.approx(
                1e-4 * float(value), rel=1e-10, abs=1e-18), (name, key)
    assert {'arm_link_base', 'arm_link6', 'gripper_adapter_link',
            'gripper_robotiq_140_base_link', 'wrist_camera_bracket_link',
            'wrist_camera_mount_link', 'wrist_camera_sensor_link'} <= scaled
    assert any('finger' in name for name in scaled)
    assert ET.tostring(inherited) == ET.tostring(physical if global_profile == 'physical' else light)
    for model in (inherited, physical, light):
        for link in model.findall('link'):
            inertial = link.find('inertial')
            if inertial is not None:
                link.remove(inertial)
    assert ET.tostring(inherited) == ET.tostring(physical) == ET.tostring(light)


def test_invalid_manipulator_inertial_profile(expand):
    with pytest.raises(xacro.XacroException, match='manipulator_inertial_profile must be'):
        expand('mujoco', manipulator_inertial_profile='invalid')

@pytest.mark.parametrize('backend', ['gazebo', 'mujoco'])
@pytest.mark.parametrize('entry', ['hsky_unified', 'hsky_manipulator'])
def test_uniform_lightweight_profile(expand, backend, entry):
    settings = {'top_accessory': 'basket_lid'} if entry == 'hsky_unified' else {}
    physical = expand(backend, entry=entry, inertial_profile='physical', **settings)
    light = expand(backend, entry=entry, inertial_profile='lightweight', **settings)
    invariant = {'base_inertial_link'} | {f'{axle}_{side}_wheel_link'
                for axle in ('front', 'rear') for side in ('left', 'right')}
    masses = []
    for link in physical.findall('link'):
        name = link.get('name')
        reduced = light.find(f"link[@name='{name}']")
        assert reduced is not None
        original = link.find('inertial')
        scaled = reduced.find('inertial')
        if original is None:
            assert scaled is None
            continue
        factor = 1.0 if name in invariant else 1e-4
        expected = float(original.find('mass').get('value')) * factor
        actual = float(scaled.find('mass').get('value'))
        assert actual == pytest.approx(expected, rel=1e-10, abs=1e-15), name
        assert original.find('origin').attrib == scaled.find('origin').attrib, name
        for key, value in original.find('inertia').attrib.items():
            assert float(scaled.find('inertia').get(key)) == pytest.approx(
                factor * float(value), rel=1e-10, abs=1e-18), (name, key)
        masses.append(actual)
        link.remove(original)
        reduced.remove(scaled)
    assert ET.tostring(physical) == ET.tostring(light)
    if entry == 'hsky_unified':
        assert 56.582 < sum(masses) < 56.585


@pytest.mark.parametrize('backend', ['gazebo', 'mujoco'])
def test_wheel_slip_is_optional_and_gazebo_only(expand, backend):
    default = expand(backend)
    off = expand(backend, use_wheel_slip='false')
    on = expand(backend, use_wheel_slip='true')
    assert ET.tostring(default) == ET.tostring(off)
    plugins = [(tag, plugin) for tag in on.findall('gazebo') for plugin in tag.findall('plugin')
               if plugin.get('name') == 'ignition::gazebo::systems::WheelSlip']
    if backend == 'gazebo':
        [(tag, plugin)] = plugins
        assert len(plugin.findall('wheel')) == 4
        for wheel in plugin.findall('wheel'):
            assert wheel.findtext('wheel_normal_force') == '140'
            assert wheel.findtext('slip_compliance_lateral') == '0.05'
            assert wheel.findtext('slip_compliance_longitudinal') == '0.02'
        on.remove(tag)
    else:
        assert not plugins
    assert ET.tostring(off) == ET.tostring(on)
