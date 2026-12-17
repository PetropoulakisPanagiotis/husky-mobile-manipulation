"""Analytical regression tests for the ROS-independent COM calculator."""
import math
from pathlib import Path
import runpy
import subprocess
import sys

import pytest
import yaml

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'compute_center_of_mass.py'
calculate = runpy.run_path(str(SCRIPT))['calculate']
URDF = '''<robot name="example">
  <link name="base_footprint"><inertial><mass value="3"/></inertial></link>
  <link name="arm"><inertial><origin xyz="1 0 0"/><mass value="1"/></inertial></link>
  <link name="tip"><inertial><mass value="2"/></inertial></link>
  <joint name="arm_joint" type="revolute"><parent link="base_footprint"/><child link="arm"/>
    <origin xyz="0 0 1"/><axis xyz="0 0 1"/></joint>
  <joint name="slider" type="prismatic"><parent link="arm"/><child link="tip"/>
    <axis xyz="1 0 0"/><mimic joint="arm_joint" multiplier="0" offset="0.5"/></joint>
</robot>'''


def test_rotated_arm_and_mimic():
    result = calculate(URDF, 'base_footprint', {'arm_joint': math.pi/2})
    assert result['total_mass_kg'] == 6
    assert result['com_xyz_m'] == pytest.approx([0, 1/3, 0.5])
    assert result['joint_positions_rad_or_m']['slider'] == 0.5


def test_alternate_frame():
    result = calculate(URDF, 'arm', {'arm_joint': 0})
    assert result['com_xyz_m'] == pytest.approx([1/3, 0, -0.5])


def test_missing_joint_is_explicit():
    with pytest.raises(ValueError, match='Missing position'):
        calculate(URDF, 'base_footprint', {})
    assert calculate(URDF, 'base_footprint', {}, True)['assumed_zero_joints'] == ['arm_joint']


def test_cli_exports_from_ros_dump(tmp_path):
    model = tmp_path / 'description.yaml'
    model.write_text(yaml.safe_dump({'/robot/robot_state_publisher': {'ros__parameters': {'robot_description': URDF}}}))
    pose = tmp_path / 'joints.yaml'
    pose.write_text('name: [arm_joint, slider, external_joint]\nposition: [0.0, 0.5, 1.0]\n---\n')
    subprocess.run([sys.executable, str(SCRIPT), str(model), '--joint-state-yaml', str(pose),
                    '--output-dir', str(tmp_path)], check=True)
    params = yaml.safe_load((tmp_path/'center_of_mass_nominal.yaml').read_text())['/**']['ros__parameters']
    report = yaml.safe_load((tmp_path/'report_nominal.yaml').read_text())
    assert params['estimate_valid'] is True
    assert params['top_accessory'] == report['top_accessory'] == 'none'
    assert 'mode' not in params and 'mode' not in report
    assert params['total_mass_kg'] == 6
    assert params['com_x'] == pytest.approx(1/3)
    assert report['ignored_joint_state_names'] == ['slider', 'external_joint']
    assert len(report['urdf_sha256']) == 64


def test_offline_mass_overrides_basket_lid_and_payload():
    api = runpy.run_path(str(SCRIPT))
    robot = '''<robot name="test"><link name="base_footprint"><inertial><mass value="10"/></inertial></link>
    <link name="front_storage_box_link"><inertial><mass value="0.001"/></inertial>
    <collision name="front_storage_box_lid"/></link>
    <joint name="basket_joint" type="fixed"><parent link="base_footprint"/>
    <child link="front_storage_box_link"/><origin xyz="1 0 0"/></joint></robot>'''
    model = {'basket': {'mass_kg': 2, 'com_xyz_m': [0, 0, 0]},
             'lid': {'mass_kg': 1, 'com_xyz_m': [0, 0, 1]},
             'payload': {'mass_kg': 3, 'link': 'front_storage_box_link', 'com_xyz_m': [0, 0, 0.5]}}
    assert api['accessory_of'](robot) == 'basket_lid'
    updated, applied, absent = api['apply_mass_model'](robot, model)
    result = calculate(updated, 'base_footprint', {})
    assert result['total_mass_kg'] == 16
    assert result['com_xyz_m'] == pytest.approx([6/16, 0, 2.5/16])
    assert applied == ['front_storage_box_link', 'offline_com_payload']
    assert not absent
    assert calculate(robot, 'base_footprint', {})['total_mass_kg'] == pytest.approx(10.001)
    open_robot = robot.replace('<collision name="front_storage_box_lid"/>', '')
    assert api['accessory_of'](open_robot) == 'basket'
    updated, _, _ = api['apply_mass_model'](open_robot, model)
    assert calculate(updated, 'base_footprint', {})['total_mass_kg'] == 15


def test_cli_rejects_wrong_accessory(tmp_path):
    model = tmp_path / 'test.urdf'
    model.write_text(URDF)
    result = subprocess.run([sys.executable, str(SCRIPT), str(model), '--accessory', 'basket_lid',
                             '--assume-zero', '--output-dir', str(tmp_path)], capture_output=True, text=True)
    assert result.returncode == 2
    assert 'URDF accessory is none' in result.stderr
    assert not (tmp_path/'center_of_mass_nominal.yaml').exists()


def test_cli_keeps_both_models(tmp_path):
    model = tmp_path / 'test.urdf'
    model.write_text(URDF)
    overrides = tmp_path / 'mass.yaml'
    overrides.write_text('mass_scales: {arm: 2.0}\n')
    cmd = [sys.executable, str(SCRIPT), str(model), '--joint', 'arm_joint=0',
           '--output-dir', str(tmp_path)]
    subprocess.run(cmd, check=True)
    nominal = tmp_path / 'center_of_mass_nominal.yaml'
    original = nominal.read_bytes()
    subprocess.run(cmd + ['--mass-model', str(overrides)], check=True)
    assert nominal.read_bytes() == original
    physical = yaml.safe_load((tmp_path / 'center_of_mass_physical.yaml').read_text())['/**']['ros__parameters']
    assert physical['estimate_kind'] == 'unvalidated_physical_estimate'
    assert physical['total_mass_kg'] == 7
    assert yaml.safe_load((tmp_path / 'report_nominal.yaml').read_text())['total_mass_kg'] == 6
    assert yaml.safe_load((tmp_path / 'report_physical.yaml').read_text())['total_mass_kg'] == 7


@pytest.mark.parametrize('accessory', ['none', 'basket', 'basket_lid'])
@pytest.mark.parametrize('mode,kind', [('nominal', 'nominal_urdf'),
                                     ('physical', 'unvalidated_physical_estimate')])
def test_shared_accessory_templates(accessory, mode, kind):
    root = SCRIPT.parents[1] / 'config' / 'mass_properties'
    folder = root / accessory
    params = yaml.safe_load((folder / f'center_of_mass_{mode}.yaml').read_text())['/**']['ros__parameters']
    report = yaml.safe_load((folder / f'report_{mode}.yaml').read_text())
    assert params['top_accessory'] == report['top_accessory'] == accessory
    assert params['estimate_kind'] == kind
    assert 'mode' not in params and 'mode' not in report
    assert {p.name for p in root.iterdir() if p.is_dir()} == {'none', 'basket', 'basket_lid'}


@pytest.mark.parametrize('accessory', ['none', 'basket', 'basket_lid'])
@pytest.mark.parametrize('use_sim_time', ['true', 'false'])
@pytest.mark.parametrize('mode', ['nominal', 'physical', 'both'])
def test_launch_uses_shared_config(accessory, use_sim_time, mode, monkeypatch):
    pytest.importorskip('launch_ros')
    from launch import LaunchContext
    from unittest.mock import Mock

    package = SCRIPT.parents[1]
    api = runpy.run_path(str(package / 'launch' / 'center_of_mass.launch.py'))
    globals_ = api['_start'].__globals__
    context = LaunchContext()
    context.launch_configurations.update(namespace='/test', use_sim_time=use_sim_time,
                                         top_accessory=accessory, center_of_mass_config='auto', inertial_profile='lightweight',
                                         center_of_mass_mode=mode)
    prefix = 'package://hsky_description/'
    resolve = Mock(side_effect=lambda source, arg: str(package / source.removeprefix(prefix)))
    node = Mock(side_effect=lambda **kwargs: kwargs)
    monkeypatch.setitem(globals_, 'resolve_platform_file', resolve)
    monkeypatch.setitem(globals_, 'Node', node)
    nodes = api['_start'](context)
    modes = ['nominal', 'physical'] if mode == 'both' else [mode]
    assert len(nodes) == len(modes)
    for selected, result in zip(modes, nodes):
        relative = f'config/mass_properties/{accessory}/center_of_mass_{selected}.yaml'
        assert result['parameters'][0] == str(package / relative)
        resolve.assert_any_call(prefix + relative, 'center_of_mass_config')
        if mode == 'both':
            assert result['name'].endswith(selected)
            assert result['parameters'][1]['com_frame'] == f'{selected}_center_of_mass'
            assert ('mass_properties/center_of_mass', f'mass_properties/center_of_mass_{selected}') in result['remappings']
    context.launch_configurations['center_of_mass_config'] = '/custom/com.yaml'
    if mode == 'both':
        with pytest.raises(RuntimeError, match='requires'):
            api['_start'](context)
        return
    resolve.side_effect = None
    resolve.return_value = str(package / f'config/mass_properties/{accessory}/center_of_mass_{mode}.yaml')
    api['_start'](context)
    assert resolve.call_args.args == ('/custom/com.yaml', 'center_of_mass_config')
    other = 'basket' if accessory == 'none' else 'none'
    resolve.return_value = str(package / f'config/mass_properties/{other}/center_of_mass_{mode}.yaml')
    with pytest.raises(RuntimeError, match='does not match'):
        api['_start'](context)
    other_mode = 'physical' if mode == 'nominal' else 'nominal'
    resolve.return_value = str(package / f'config/mass_properties/{accessory}/center_of_mass_{other_mode}.yaml')
    with pytest.raises(RuntimeError, match='does not match mode'):
        api['_start'](context)


@pytest.mark.parametrize('base_mass,expected_mode', [(0.00027, 'nominal'), (2.7, 'physical')])
def test_urdf_profile_exports_and_double_scaling(tmp_path, base_mass, expected_mode):
    urdf = URDF.replace('name="arm"', 'name="arm_link_base"').replace(
        'link="arm"', 'link="arm_link_base"').replace('<mass value="1"/>', f'<mass value="{base_mass}"/>')
    source = tmp_path / 'robot.urdf'
    source.write_text(urdf)
    cmd = [sys.executable, str(SCRIPT), str(source), '--joint', 'arm_joint=0', '--output-dir', str(tmp_path)]
    subprocess.run(cmd, check=True)
    report = yaml.safe_load((tmp_path / f'report_{expected_mode}.yaml').read_text())
    assert report['mass_source'] == 'urdf'
    assert report['total_mass_kg'] == pytest.approx(5 + base_mass)
    assert report['inertial_profile'] == ('physical' if expected_mode == 'physical' else 'lightweight')
    if expected_mode == 'physical':
        model = tmp_path / 'overrides.yaml'
        model.write_text('mass_scales: {arm_link_base: 10000.0}\n')
        result = subprocess.run(cmd + ['--mass-model', str(model)], capture_output=True, text=True)
        assert result.returncode == 2 and 'double scaling' in result.stderr
        assert yaml.safe_load((tmp_path / 'report_physical.yaml').read_text()) == report


@pytest.mark.parametrize('profile,expected', [('lightweight', 'nominal'), ('physical', 'physical')])
def test_auto_launch_follows_profile(profile, expected, monkeypatch, tmp_path):
    pytest.importorskip('launch_ros')
    from launch import LaunchContext
    package = SCRIPT.parents[1]
    api = runpy.run_path(str(package / 'launch' / 'center_of_mass.launch.py'))
    globals_ = api['_start'].__globals__
    context = LaunchContext()
    context.launch_configurations.update(namespace='/test', use_sim_time='true', top_accessory='none',
                                         center_of_mass_config='auto', center_of_mass_mode='auto',
                                         inertial_profile=profile)
    path = tmp_path / f'center_of_mass_{expected}.yaml'
    kind = 'nominal_urdf' if expected == 'nominal' else 'unvalidated_physical_estimate'
    params = {'top_accessory': 'none', 'estimate_kind': kind, 'estimate_valid': True,
              'inertial_profile': profile, 'mass_source': 'urdf'}
    path.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
    def resolve(source, arg):
        assert source.endswith(path.name)
        return str(path)
    monkeypatch.setitem(globals_, 'resolve_platform_file', resolve)
    monkeypatch.setitem(globals_, 'Node', lambda **kwargs: kwargs)
    assert api['_start'](context)[0]['parameters'][0] == str(path)
    if profile == 'physical':
        params.update(inertial_profile='lightweight', mass_source='offline_overrides')
        path.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
        with pytest.raises(RuntimeError, match='not from a physical-profile URDF'):
            api['_start'](context)


def test_xacro_inertial_profiles():
    xacro = pytest.importorskip('xacro')
    pytest.importorskip('ament_index_python')
    from ament_index_python.packages import get_package_share_directory
    from unittest.mock import patch
    import xml.etree.ElementTree as ET
    import numpy as np
    package = SCRIPT.parents[1]
    def source_share(name):
        return str(package) if name == 'hsky_description' else get_package_share_directory(name)
    with patch('ament_index_python.packages.get_package_share_directory', source_share):
        models = [ET.fromstring(xacro.process_file(str(package / 'urdf/hsky_unified.urdf.xacro'),
                  mappings={'inertial_profile': profile, 'top_accessory': 'basket_lid',
                            'backend': 'gazebo', 'use_control': 'false'}).toxml())
                  for profile in ('lightweight', 'physical')]
        simulated_models = [ET.fromstring(xacro.process_file(str(package / 'urdf/hsky_unified.urdf.xacro'),
                            mappings={'backend': 'mujoco', 'use_control': 'true', 'top_accessory': 'basket_lid',
                                      'inertial_profile': profile}).toxml())
                            for profile in ('lightweight', 'physical')]
    api = runpy.run_path(str(SCRIPT))

    def inertial(model, name):
        return model.find(f'link[@name="{name}"]/inertial')
    def mass(model, name):
        return float(inertial(model, name).find('mass').get('value'))
    for profile, simulated, expected in zip(('lightweight', 'physical'), simulated_models, models):
        assert api['inertial_profile_of'](ET.tostring(simulated)) == profile
        assert simulated.findtext('ros2_control/hardware/plugin') == 'mujoco_ros2_control/MujocoSystemInterface'
        for link in expected.findall('link'):
            name = link.get('name')
            source = inertial(expected, name)
            target = inertial(simulated, name)
            if source is not None:
                assert target is not None
                for tag in ('mass', 'origin', 'inertia'):
                    left, right = source.find(tag), target.find(tag)
                    assert (left.attrib if left is not None else None) == (right.attrib if right is not None else None)
            else:
                assert target is None
    legacy = simulated_models[1]
    inertial(legacy, 'top_frame_link').find('mass').set('value', '0.0001')
    assert api['inertial_profile_of'](ET.tostring(legacy)) == 'mixed'
    with pytest.raises(ValueError, match='double scaling'):
        api['apply_mass_model'](ET.tostring(legacy), {})
    light, physical = models
    model = yaml.safe_load((package / 'config/mass_properties/physical_mass_estimate.yaml').read_text())
    restored, _, absent = api['apply_mass_model'](ET.tostring(light), model)
    assert not absent
    for link in physical.findall('link'):
        if link.find('inertial/mass') is None:
            continue
        name = link.get('name')
        assert mass(ET.fromstring(restored), name) == pytest.approx(mass(physical, name)), name
    ref = api['calculate'](ET.tostring(physical), 'base_forward_link', {}, True)
    result = api['calculate'](restored, 'base_forward_link', {}, True)
    assert result['total_mass_kg'] == pytest.approx(ref['total_mass_kg'])
    assert result['com_xyz_m'] == pytest.approx(ref['com_xyz_m'])
    for name in ['arm_link_base'] + [f'arm_link{i}' for i in range(1, 7)]:
        assert mass(physical, name) == pytest.approx(10000 * mass(light, name))
        li, pi = [inertial(model, name).find('inertia') for model in models]
        for k in li.attrib:
            assert float(pi.get(k)) == pytest.approx(10000 * float(li.get(k)))
    names = [e.get('name') for e in physical.findall('link') if e.find('inertial/mass') is not None]
    gripper = sum(mass(physical, n) for n in names if n.startswith('gripper_'))
    assert gripper == pytest.approx(1.025)
    for name, value in {'top_frame_link': 3., 'ouster_stand_link': 1., 'ouster_brace_link': .5,
                        'ouster_ped_link': .2, 'ouster_link': .5, 'front_hokuyo_link': .13,
                        'wrist_camera_sensor_link': .116, 'basket_camera_sensor_link': .116}.items():
        assert mass(physical, name) == pytest.approx(value)
        tensor = inertial(physical, name).find('inertia')
        a, b, c, e, f, g = (float(tensor.get(k)) for k in ('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz'))
        eig = np.linalg.eigvalsh([[a,b,c],[b,e,f],[c,f,g]])
        assert eig[0] > 0 and eig[2] <= eig[0] + eig[1] + 1e-12
    def signature(element):
        if element is None:
            return None
        return (element.tag, element.attrib, (element.text or '').strip(),
                tuple(signature(child) for child in element if child.tag != 'inertial'))
    assert signature(light) == signature(physical)
    name = 'front_storage_box_link'
    assert mass(physical, name) == pytest.approx(2.5)
    assert mass(light, name) == pytest.approx(2.5e-4)
    li, pi = [inertial(model, name) for model in models]
    assert li.find('origin').attrib == pi.find('origin').attrib
    for k in li.find('inertia').attrib:
        assert float(pi.find('inertia').get(k)) == pytest.approx(
            10000 * float(li.find('inertia').get(k)))


def test_legacy_mixed_model_cannot_overwrite_reports(tmp_path):
    source = tmp_path / 'mixed.urdf'
    source.write_text('''<robot name="legacy"><link name="top_frame_link"><inertial><mass value="0.0001"/></inertial></link>
      <link name="arm_link_base"><inertial><mass value="2.7"/></inertial></link>
      <joint name="mount" type="fixed"><parent link="top_frame_link"/><child link="arm_link_base"/></joint></robot>''')
    paths = [tmp_path / f'{prefix}_{mode}.yaml' for prefix in ('report', 'center_of_mass')
             for mode in ('nominal', 'physical')]
    for path in paths:
        path.write_text('existing: preserved\n')
    result = subprocess.run([sys.executable, str(SCRIPT), str(source), '--frame', 'top_frame_link',
                             '--output-dir', str(tmp_path)], capture_output=True, text=True)
    assert result.returncode == 2 and 'Mixed/legacy' in result.stderr
    assert all(path.read_text() == 'existing: preserved\n' for path in paths)


def test_frozen_joint_override_is_not_silently_ignored():
    frozen = URDF.replace('name="arm_joint" type="revolute"', 'name="arm_joint" type="fixed"')
    with pytest.raises(ValueError, match='Cannot override fixed'):
        calculate(frozen, 'base_footprint', {'arm_joint': .4})


def test_unclassified_model_cannot_overwrite_known_profile(tmp_path):
    source = tmp_path / 'unknown.urdf'
    source.write_text(URDF)
    nominal = tmp_path / 'report_nominal.yaml'
    nominal.write_text('inertial_profile: lightweight\n')
    result = subprocess.run([sys.executable, str(SCRIPT), str(source), '--joint', 'arm_joint=0',
                             '--output-dir', str(tmp_path)], capture_output=True, text=True)
    assert result.returncode == 2 and 'Unclassified URDF cannot overwrite' in result.stderr
    assert nominal.read_text() == 'inertial_profile: lightweight\n'


@pytest.mark.parametrize('frame_mass, profile, mode', [(3.0, 'physical', 'physical'),
                                                     (0.0003, 'lightweight', 'nominal')])
def test_arm_free_profile_export(tmp_path, frame_mass, profile, mode):
    # Minimal analytic Husky-shaped tree with its mounting frame but no arm.
    source = tmp_path / 'base_only.urdf'
    source.write_text(f'''<robot name="base_only">
      <link name="base_forward_link"><inertial><mass value="10"/></inertial></link>
      <link name="top_frame_link"><inertial><mass value="{frame_mass}"/></inertial></link>
      <link name="arm_mount_link"/>
      <joint name="frame" type="fixed"><parent link="base_forward_link"/>
        <child link="top_frame_link"/><origin xyz="1 0 0"/></joint>
      <joint name="mount" type="fixed"><parent link="top_frame_link"/>
        <child link="arm_mount_link"/></joint>
    </robot>''')
    subprocess.run([sys.executable, str(SCRIPT), str(source), '--frame', 'base_forward_link',
                    '--output-dir', str(tmp_path)], check=True)
    report = yaml.safe_load((tmp_path / f'report_{mode}.yaml').read_text())
    assert report['inertial_profile'] == profile
    assert report['total_mass_kg'] == pytest.approx(10 + frame_mass)
    assert report['com_xyz_m'] == pytest.approx([frame_mass/(10+frame_mass), 0, 0])

def test_custom_mixed_report_does_not_replace_standard_reports(tmp_path):
    source = tmp_path / 'mixed.urdf'
    source.write_text('''<robot name="mixed">
      <link name="top_frame_link"><inertial><mass value="3"/></inertial></link>
      <link name="arm_link_base"><inertial><mass value="0.00027"/></inertial></link>
      <joint name="mount" type="fixed"><parent link="top_frame_link"/>
        <child link="arm_link_base"/><origin xyz="1 0 0"/></joint></robot>''')
    standard = tmp_path / 'report_physical.yaml'
    standard.write_text('existing: preserved\n')
    subprocess.run([sys.executable, str(SCRIPT), str(source), '--frame', 'top_frame_link',
                    '--report-only', '--output-dir', str(tmp_path)], check=True)
    report = yaml.safe_load((tmp_path / 'report_custom.yaml').read_text())
    assert report['inertial_profile'] == 'mixed'
    assert report['total_mass_kg'] == pytest.approx(3.00027)
    assert report['model_kind'] == 'custom_urdf_mass_model'
    assert standard.read_text() == 'existing: preserved\n'
    assert not list(tmp_path.glob('center_of_mass_*.yaml'))

def test_offline_basket_scale_preserves_installed_geometry_and_com():
    api = runpy.run_path(str(SCRIPT))
    robot = """<robot name="test"><link name="base_footprint"><inertial><mass value="10"/></inertial></link>
      <link name="front_storage_box_link"><inertial><mass value="0.0002"/><origin xyz="0.03 0 -0.08"/></inertial></link>
      <joint name="basket" type="fixed"><parent link="base_footprint"/><child link="front_storage_box_link"/></joint></robot>"""
    result, applied, absent = api['apply_mass_model'](robot, {'mass_scales': {'front_storage_box_link': 10000}})
    assert applied == ['front_storage_box_link'] and not absent
    report = calculate(result, 'base_footprint', {})
    assert report['total_mass_kg'] == pytest.approx(12)
    assert report['com_xyz_m'] == pytest.approx([0.03/6, 0, -0.08/6])
