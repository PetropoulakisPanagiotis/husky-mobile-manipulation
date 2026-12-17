"""Native compiled-model consistency and stationary servo regression (MuJoCo 4).

The C++ probe is linked to the same pinned library as generate_scene. Reports
are printed by pytest; saved nominal/physical COM YAMLs are never written.
"""

import itertools
import os
from pathlib import Path
import runpy
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import xacro
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_path
from hsky_common.freeze_manipulator import freeze_manipulator, load_frozen_pose
from hsky_mujoco.scene import compose_scene


# Absolute model-consistency tolerances, not real-robot measurement accuracy.
MASS_ATOL_KG = 1e-3
COM_ATOL_M = 1e-4
FRAME_ATOL = 1e-4
BASE = 'base_forward_link'
WHEELS = {f'{axle}_{side}_wheel_joint' for axle in ('front', 'rear') for side in ('left', 'right')}


def frames(api, robot, positions):
    poses = {BASE: np.eye(4)}
    joints = {j.find('child').get('link'): j for j in robot.findall('joint')}
    def pose(name):
        if name not in poses:
            j = joints[name]
            poses[name] = (pose(j.find('parent').get('link')) @ api['transform'](j.find('origin')) @
                           api['joint_motion'](j, positions.get(j.get('name'), 0.)))
        return poses[name]
    return {link.get('name'): pose(link.get('name')) for link in robot.findall('link')}


def inertia_about_com(api, robot, poses, com):
    inertia = np.zeros((3, 3))
    invalid = []
    for link in robot.findall('link'):
        inertial = link.find('inertial')
        if inertial is None:
            continue
        m = float(inertial.find('mass').get('value'))
        t = inertial.find('inertia')
        if m == 0:
            continue
        xx, xy, xz, yy, yz, zz = (float(t.get(k)) for k in ('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz'))
        I = np.array([[xx,xy,xz],[xy,yy,yz],[xz,yz,zz]])
        e = np.linalg.eigvalsh(I)
        if e[0] <= 0 or e[2] > e[0] + e[1] + 1e-12:
            invalid.append(link.get('name'))
        T = poses[link.get('name')] @ api['transform'](inertial.find('origin'))
        r = T[:3, 3] - com
        R = T[:3, :3]
        inertia += R @ I @ R.T + m * (r @ r * np.eye(3) - np.outer(r, r))
    return inertia, invalid


def probe(scene, positions, *, step=False):
    cmd = [os.environ['HSKY_MUJOCO_MODEL_PROBE'], str(scene), *(f'{name}={q:.17g}' for name, q in positions.items())]
    if step:
        cmd.append('--step=2')
    result = subprocess.run(cmd, check=True, capture_output=True, text=True, timeout=60)
    if result.stderr:
        print(result.stderr)
    output = {'bodies': [], 'joint': set(), 'actuator': set(), 'site': {}, 'after_site': {}}
    for line in result.stdout.splitlines():
        tokens = line.split()
        if not tokens:
            continue
        key, *data = tokens
        if key == 'body':
            output['bodies'].append(np.array(data[1:], dtype=float))
        elif key in ('joint', 'actuator'):
            output[key].add(data[0])
        elif key in ('site', 'after_site'):
            output[key][data[0]] = np.array(data[1:], dtype=float)
        elif key in ('mass', 'com', 'stability'):
            output[key] = np.array(data, dtype=float)
        else:
            print(line)  # compiler diagnostics
    return output


@pytest.fixture(scope='module', params=list(itertools.product(('physical', 'lightweight'), ('none', 'basket_lid'), (False, True))),
                ids=lambda p: f'{p[0]}-{p[1]}-{"frozen" if p[2] else "articulated"}')
def compiled(request, tmp_path_factory):
    profile, accessory, frozen = request.param
    description = get_package_share_path('hsky_description')
    api = runpy.run_path(str(Path(get_package_prefix('hsky_description')) / 'lib/hsky_description/compute_center_of_mass.py'))
    robot = ET.fromstring(xacro.process_file(str(description / 'urdf/hsky_unified.urdf.xacro'), mappings={
        'backend': 'mujoco', 'inertial_profile': profile, 'top_accessory': accessory,
        'use_control': 'true', 'use_manipulator_control': 'false' if frozen else 'true',
        'use_wrist_camera': 'true',
    }).toxml())
    frozen_pose = load_frozen_pose(description / 'config/manipulator/frozen_pose.yaml')
    assert api['inertial_profile_of'](ET.tostring(robot)) == profile
    if frozen:
        freeze_manipulator(robot, frozen_pose)
    folder = tmp_path_factory.mktemp(f'{profile}-{accessory}-{frozen}')
    world = folder / 'world.xml'
    # The separate 2 kg body proves that total world mass is NOT the robot mass.
    world.write_text('''<mujocoinclude><worldbody>
      <geom type="plane" size="0 0 .1" priority="1" friction="1 .03 .001"/>
      <body name="fixture" pos="20 0 .5"><freejoint/>
        <inertial pos="0 0 0" mass="2" diaginertia=".008 .008 .008"/>
        <geom type="sphere" size=".1" mass="0"/></body>
      </worldbody></mujocoinclude>''')
    with pytest.MonkeyPatch.context() as mp:
        mp.setenv('XDG_CACHE_HOME', str(folder / 'cache'))
        scene, temporary = compose_scene(robot, description / 'urdf', world, '',
                                         spawn=(.4, -.7, .145, .6))
    try:
        yield api, robot, scene, frozen_pose, request.param
    finally:
        if temporary is not None:
            temporary.cleanup()


def assert_structure(model, report, frozen):
    joints = set(report['joint_positions_rad_or_m'])
    assert model['joint'] == joints | {'floating_base_joint'}
    if frozen:
        assert joints == WHEELS and model['actuator'] == WHEELS
    else:
        assert len(joints-WHEELS) == 12  # six arm + six gripper joints (five mimic)
        assert model['actuator'] == WHEELS | {f'arm_joint{i}' for i in range(1,7)} | {'gripper_finger_joint'}


def test_robot_subtree_mass_and_com(compiled):
    api, robot, scene, frozen_pose, (profile, accessory, frozen) = compiled
    initial = {f'arm_joint{i}': q for i, q in enumerate([0., 0., -1.57, 0., 1.57, 1.57], 1)}
    initial['gripper_finger_joint'] = .30
    alternate = dict(frozen_pose, arm_joint1=.3, arm_joint2=-.8, arm_joint3=-1.2,
                     arm_joint4=.4, arm_joint5=1.5, arm_joint6=-.5, gripper_finger_joint=.25)
    poses = [('frozen', {})] if frozen else [('frozen-reference', frozen_pose), ('initial', initial), ('alternate', alternate)]
    for name, positions in poses:
        report = api['calculate'](ET.tostring(robot), BASE, positions, True)
        # Set all hinge positions, including mimic followers, before mj_forward.
        resolved = report['joint_positions_rad_or_m']
        model = probe(scene, resolved)
        assert_structure(model, report, frozen)
        mass, world_mass = model['mass']
        com = model['com']
        mass_error = abs(mass - report['total_mass_kg'])
        com_error = float(np.linalg.norm(com-np.array(report['com_xyz_m'])))
        assert world_mass-mass == pytest.approx(2., abs=MASS_ATOL_KG)
        assert sum(b[0] for b in model['bodies']) == pytest.approx(mass, abs=MASS_ATOL_KG)
        tf = frames(api, robot, resolved)
        expected_I, invalid = inertia_about_com(api, robot, tf, np.array(report['com_xyz_m']))
        actual_I = np.zeros((3,3))
        for b in model['bodies']:
            m, p, R, moments = b[0], b[1:4], b[4:13].reshape(3,3), b[13:16]
            r = p-com
            actual_I += R @ np.diag(moments) @ R.T + m*(r@r*np.eye(3)-np.outer(r,r))
        residual = np.linalg.norm(actual_I-expected_I)
        print(f'{profile}/{accessory}/{name}: URDF={report["total_mass_kg"]:.9f} kg, '
              f'MuJoCo={mass:.9f} kg, mass error={mass_error:.9g} kg, '
              f'COM URDF={report["com_xyz_m"]}, MuJoCo={com.tolist()}, COM error={com_error:.9g} m; '
              f'compiled robot bodies={len(model["bodies"])}, URDF massive links={len(report["massive_links"])}, '
              f'aggregate inertia Frobenius residual={residual:.9g} kg m^2, '
              f'raw invalid principal-inertia triangles={invalid}')
        # balanceinertia=true can correct principal moments. Report the aggregate
        # tensor difference (including serialization/fusion); do not change masses
        # or claim this uniquely identifies per-body compiler corrections.
        assert mass_error <= MASS_ATOL_KG
        assert com_error <= COM_ATOL_M
        for site, link in [('os_lidar', 'os_lidar'), ('front_hokuyo_link', 'front_hokuyo_link'),
                           ('pick_reference', 'arm_link_base'), ('wrist_camera_sensor_link', 'wrist_camera_sensor_link')]:
            assert site in model['site']
            assert model['site'][site] == pytest.approx(np.r_[tf[link][:3,3], tf[link][:3,:3].ravel()], abs=FRAME_ATOL), site


def test_stationary_servo_and_frozen_stability(compiled):
    api, robot, scene, frozen_pose, (profile, accessory, frozen) = compiled
    if accessory != 'basket_lid':
        pytest.skip('Stationary stability diagnostic uses basket_lid; mass/COM covers both accessories')
    # Match the configured bridge's startup arm pose (not the frozen pose).
    positions = {}
    if not frozen:
        for joint in robot.findall('ros2_control/joint'):
            value = joint.findtext("state_interface[@name='position']/param[@name='initial_value']")
            if value is not None:
                positions[joint.get('name')] = float(value)
    report = api['calculate'](ET.tostring(robot), BASE, positions, True)
    model = probe(scene, report['joint_positions_rad_or_m'], step=True)
    assert_structure(model, report, frozen)
    finite, elapsed, bad, joint_error, joint_speed, xy = model['stability']
    print(f'{profile}/{accessory}/frozen={frozen}: finite={finite}, elapsed={elapsed:.6f} s, '
          f'bad-state warnings={bad}, peak joint deviation={joint_error:.6g} rad, '
          f'peak joint speed={joint_speed:.6g} rad/s, base horizontal drift={xy:.6g} m')
    assert finite == 1 and bad == 0 and elapsed >= 1.99
    # Short stationary screen, not proof of stability during driving/manipulation.
    # Keep failing lightweight cases visible; do not silently restore mixed masses.
    assert xy <= .15
    if frozen:
        assert joint_error == 0 and joint_speed == 0
        for site in model['site']:
            assert model['site'][site] == pytest.approx(model['after_site'][site], abs=FRAME_ATOL)
    else:
        assert joint_error <= .20
        assert joint_speed <= 10.0


@pytest.mark.parametrize('has_arm', [False, True], ids=['arm_free', 'frozen_lightweight_arm'])
def test_reduced_mass_native_model(tmp_path, monkeypatch, has_arm):
    description = get_package_share_path('hsky_description')
    api = runpy.run_path(str(Path(get_package_prefix('hsky_description')) / 'lib/hsky_description/compute_center_of_mass.py'))
    robot = ET.fromstring(xacro.process_file(str(description / 'urdf/hsky_unified.urdf.xacro'), mappings={
        'backend': 'mujoco', 'inertial_profile': 'physical', 'top_accessory': 'basket',
        'use_control': 'true', 'use_manipulator': str(has_arm).lower(),
        'use_manipulator_control': 'false', 'use_wrist_camera': 'true',
        'manipulator_inertial_profile': 'lightweight' if has_arm else 'inherit',
    }).toxml())
    if has_arm:
        freeze_manipulator(robot, load_frozen_pose(description / 'config/manipulator/frozen_pose.yaml'))
    world = tmp_path / 'world.xml'
    world.write_text('<mujocoinclude><worldbody><geom type="plane" size="0 0 .1" '
                     'priority="1" friction="0.6 .03 .001"/></worldbody></mujocoinclude>')
    monkeypatch.setenv('XDG_CACHE_HOME', str(tmp_path / 'cache'))
    scene, temporary = compose_scene(robot, description / 'urdf', world, '')
    try:
        report = api['calculate'](ET.tostring(robot), BASE, {}, True)
        model = probe(scene, report['joint_positions_rad_or_m'], step=True)
        assert_structure(model, report, True)  # Same four active wheel joints as frozen mode.
        assert model['mass'][0] == pytest.approx(report['total_mass_kg'], abs=MASS_ATOL_KG)
        assert model['com'] == pytest.approx(report['com_xyz_m'], abs=COM_ATOL_M)
        assert {'os_lidar', 'front_hokuyo_link'} <= model['site'].keys()
        arm_sites = {'pick_reference', 'wrist_camera_sensor_link'}
        assert arm_sites & model['site'].keys() == (arm_sites if has_arm else set())
        finite, elapsed, bad, _, _, xy = model['stability']
        assert finite == 1 and bad == 0 and elapsed >= 1.99 and xy <= .15
    finally:
        if temporary is not None:
            temporary.cleanup()
