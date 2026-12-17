import math
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from hsky_common.freeze_manipulator import freeze_manipulator, load_frozen_pose, INDEPENDENT_JOINTS


def model():
    robot = ET.Element('robot', name='test')
    for name in sorted(INDEPENDENT_JOINTS):
        joint = ET.SubElement(robot, 'joint', name=name, type='revolute')
        ET.SubElement(joint, 'origin', xyz='0.1 0.2 0.3', rpy='0 0 1.5707963267948966')
        ET.SubElement(joint, 'parent', link='base')
        ET.SubElement(joint, 'child', link=name+'_link')
        ET.SubElement(joint, 'axis', xyz='2 0 0')
        ET.SubElement(joint, 'limit', lower='-3', upper='3')
    follower = ET.fromstring('''<joint name="gripper_follower" type="revolute"><parent link="base"/>
        <child link="finger"/><axis xyz="0 1 0"/><limit lower="-3" upper="3"/>
        <mimic joint="gripper_finger_joint" multiplier="-1" offset="0.2"/></joint>''')
    robot.append(follower)
    robot.append(ET.fromstring('<joint name="wheel_joint" type="continuous"><axis xyz="0 1 0"/></joint>'))
    robot.append(ET.fromstring('<link name="base"><inertial><mass value="12"/></inertial><collision/></link>'))
    robot.append(ET.fromstring('<ros2_control name="system"><joint name="wheel_joint"/><joint name="arm_joint1"/></ros2_control>'))
    return robot


def test_freeze_composes_origin_and_resolves_mimic():
    robot = model()
    pose = dict.fromkeys(INDEPENDENT_JOINTS, 0.0)
    pose.update(arm_joint1=math.pi/2, gripper_finger_joint=0.5)
    link = ET.tostring(robot.find('link'))
    wheel = ET.tostring(robot.find("joint[@name='wheel_joint']"))
    resolved = freeze_manipulator(robot, pose)
    assert resolved['gripper_follower'] == pytest.approx(-0.3)
    joint = robot.find("joint[@name='arm_joint1']")
    assert joint.get('type') == 'fixed'
    assert np.fromstring(joint.find('origin').get('rpy'), sep=' ') == pytest.approx([math.pi/2, 0, math.pi/2])
    assert np.fromstring(joint.find('origin').get('xyz'), sep=' ') == pytest.approx([.1,.2,.3])
    assert len(robot.findall('joint/mimic')) == 0
    assert ET.tostring(robot.find('link')) == link
    assert ET.tostring(robot.find("joint[@name='wheel_joint']")) == wheel
    assert [j.get('name') for j in robot.findall('ros2_control/joint')] == ['wheel_joint']


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), -4.0, 4.0])
def test_bad_pose_does_not_mutate_robot(bad):
    robot = model()
    original = ET.tostring(robot)
    pose = dict.fromkeys(INDEPENDENT_JOINTS, 0.)
    pose['arm_joint2'] = bad
    with pytest.raises(ValueError):
        freeze_manipulator(robot, pose)
    assert ET.tostring(robot) == original


def test_mimic_cycle_rejected():
    robot = model()
    robot.find("joint[@name='gripper_follower']/mimic").set('joint','gripper_follower')
    with pytest.raises(ValueError, match='cyclic'):
        freeze_manipulator(robot, dict.fromkeys(INDEPENDENT_JOINTS, 0.))


def test_pose_file_validation(tmp_path):
    import yaml
    path = tmp_path / 'pose.yaml'
    pose = dict.fromkeys(INDEPENDENT_JOINTS, 0.)
    path.write_text(yaml.safe_dump({'joint_positions': pose}))
    assert load_frozen_pose(path) == pose
    for bad in (float('nan'), float('inf'), True, '0'):
        pose['arm_joint1'] = bad
        path.write_text(yaml.safe_dump({'joint_positions': pose}))
        with pytest.raises(ValueError):
            load_frozen_pose(path)


def test_frozen_fk_matches_independent_axis_angle():
    # Independent scipy composition, including a non-axis-aligned joint and
    # a pitch singularity. Check rotations, not the non-unique Euler angles.
    scipy = pytest.importorskip('scipy.spatial.transform')
    Rotation = scipy.Rotation
    robot = model()
    joint = robot.find("joint[@name='arm_joint2']")
    joint.find('origin').set('rpy', '.4 -1.1 .7')
    joint.find('axis').set('xyz', '1 2 -3')
    singular = robot.find("joint[@name='arm_joint3']")
    singular.find('origin').set('rpy', '0 0 0')
    singular.find('axis').set('xyz', '0 1 0')
    pose = dict.fromkeys(INDEPENDENT_JOINTS, 0.)
    pose.update(arm_joint2=.6, arm_joint3=math.pi/2)
    expected = {}
    for name in ('arm_joint2', 'arm_joint3'):
        j = robot.find(f"joint[@name='{name}']")
        axis = np.fromstring(j.find('axis').get('xyz'), sep=' ')
        axis /= np.linalg.norm(axis)
        R = Rotation.from_euler('xyz', np.fromstring(j.find('origin').get('rpy'), sep=' '))
        expected[name] = (R * Rotation.from_rotvec(axis*pose[name])).as_matrix()
    freeze_manipulator(robot, pose)
    for name, R in expected.items():
        rpy = np.fromstring(robot.find(f"joint[@name='{name}']/origin").get('rpy'), sep=' ')
        assert Rotation.from_euler('xyz', rpy).as_matrix() == pytest.approx(R, abs=1e-12)
