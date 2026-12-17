"""Physically freeze the Husky manipulator in an expanded URDF.

Only arm/gripper movable joints are transformed; links, inertials, collisions,
visuals and existing fixed joints remain unchanged. No ROS runtime required.
"""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml


INDEPENDENT_JOINTS = frozenset([*(f'arm_joint{i}' for i in range(1, 7)), 'gripper_finger_joint'])


def load_frozen_pose(path):
    data = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    if not isinstance(data, dict) or set(data) != {'joint_positions'}:
        raise ValueError('frozen_pose_file must contain only a joint_positions mapping')
    positions = data['joint_positions']
    if not isinstance(positions, dict) or set(positions) != INDEPENDENT_JOINTS:
        raise ValueError(f'Frozen pose must specify exactly {sorted(INDEPENDENT_JOINTS)}')
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
           for v in positions.values()):
        raise ValueError('Frozen joint positions must be finite numbers in radians')
    return {name: float(value) for name, value in positions.items()}


def _vector(text):
    v = np.array([float(x) for x in text.split()])
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError(f'Invalid URDF vector: {text}')
    return v


def _rpy_matrix(rpy):
    r, p, y = rpy
    sr, sp, sy = np.sin([r, p, y])
    cr, cp, cy = np.cos([r, p, y])
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


def _matrix_rpy(R):
    c = math.hypot(R[0, 0], R[1, 0])
    pitch = math.atan2(-R[2, 0], c)
    if c > 1e-12:
        return math.atan2(R[2, 1], R[2, 2]), pitch, math.atan2(R[1, 0], R[0, 0])
    # At gimbal lock select roll=0 and the equivalent yaw.
    return 0.0, pitch, math.atan2(-R[0, 1], R[1, 1])


def freeze_manipulator(robot, positions):
    """Modify an ElementTree robot in place, after validating all joint transforms.

    URDF convention: T_parent_child(q) = T_origin * Rot(axis, q).
    Resolve mimic offsets/multipliers recursively, reject cycles and limit
    violations; retain wheel joints and all link elements unchanged.
    """
    if set(positions) != INDEPENDENT_JOINTS:
        raise ValueError('Frozen pose must specify every independent manipulator joint')
    joints = {j.attrib['name']: j for j in robot.findall('joint')}
    selected = {n for n, j in joints.items() if n.startswith(('arm_', 'gripper_'))
                and j.get('type') != 'fixed'}
    independent = {n for n in selected if joints[n].find('mimic') is None}
    if independent != INDEPENDENT_JOINTS:
        raise ValueError(f'Unexpected independent manipulator joints: {sorted(independent)}')
    q = {}

    def position(name, stack=()):
        if name in stack or name not in selected:
            raise ValueError(f'Invalid/cyclic frozen mimic reference: {name}')
        if name in q:
            return q[name]
        joint = joints[name]
        mimic = joint.find('mimic')
        value = (float(positions[name]) if mimic is None else
                 float(mimic.get('multiplier', '1')) * position(mimic.attrib['joint'], (*stack, name))
                 + float(mimic.get('offset', '0')))
        if not math.isfinite(value):
            raise ValueError(f'Non-finite frozen position for {name}')
        if joint.get('type') not in ('revolute', 'continuous'):
            raise ValueError(f'Unsupported frozen joint type: {name}')
        limit = joint.find('limit')
        if joint.get('type') == 'revolute' and (limit is None or
                not float(limit.attrib['lower']) <= value <= float(limit.attrib['upper'])):
            raise ValueError(f'Frozen position outside joint limits: {name}={value}')
        q[name] = value
        return value

    updates = {}
    for name in sorted(selected):
        joint = joints[name]
        value = position(name)
        axis = joint.find('axis')
        a = _vector(axis.get('xyz', '1 0 0') if axis is not None else '1 0 0')
        norm = np.linalg.norm(a)
        if not math.isfinite(norm) or norm == 0:
            raise ValueError(f'Invalid axis for {name}')
        x, y, z = a / norm
        K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        rotation = np.eye(3) + math.sin(value)*K + (1-math.cos(value))*(K@K)
        origin = joint.find('origin')
        R = _rpy_matrix(_vector(origin.get('rpy', '0 0 0') if origin is not None else '0 0 0'))
        xyz = _vector(origin.get('xyz', '0 0 0') if origin is not None else '0 0 0')
        updates[name] = (xyz, _matrix_rpy(R @ rotation))
    # Reject a custom model which couples a non-manipulator joint to a frozen joint.
    for name, joint in joints.items():
        mimic = joint.find('mimic')
        if name not in selected and mimic is not None and mimic.get('joint') in selected:
            raise ValueError(f'Cannot freeze joint used by external mimic: {name}')
    for transmission in robot.findall('transmission'):
        if any(j.get('name') in selected for j in transmission.findall('joint')):
            raise ValueError('Frozen manipulator cannot retain a transmission for a frozen joint')
    for name, (xyz, rpy) in updates.items():
        joint = joints[name]
        origin = joint.find('origin')
        if origin is None:
            origin = ET.SubElement(joint, 'origin')
        origin.set('xyz', ' '.join(format(v, '.17g') for v in xyz))
        origin.set('rpy', ' '.join(format(v, '.17g') for v in rpy))
        joint.set('type', 'fixed')
        for child in list(joint):
            if child.tag not in ('origin', 'parent', 'child'):
                joint.remove(child)
    for control in robot.findall('ros2_control'):
        for joint in control.findall('joint'):
            if joint.get('name') in selected:
                control.remove(joint)
        if not control.findall('joint') and not control.findall('sensor') and not control.findall('gpio'):
            robot.remove(control)
    return q
