#!/usr/bin/env python3
"""Compute a nominal COM from expanded URDF and a specified joint configuration.

Requires numpy and PyYAML. Outputs mode-specific report and ROS 2 parameters for
hsky_description's center_of_mass_viz.py. No ROS runtime required.
"""
import argparse
import hashlib
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml


def vector(value):
    v = np.array([float(x) for x in value.split()])
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError(f'Invalid 3-vector: {value}')
    return v


def transform(origin):
    T = np.eye(4)
    if origin is not None:
        T[:3, 3] = vector(origin.get('xyz', '0 0 0'))
        r, p, y = vector(origin.get('rpy', '0 0 0'))
        cr, cp, cy = np.cos([r, p, y])
        sr, sp, sy = np.sin([r, p, y])
        T[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]]
    return T


def joint_motion(joint, q):
    kind = joint.attrib['type']
    T = np.eye(4)
    if kind == 'fixed':
        return T
    axis = joint.find('axis')
    a = vector(axis.get('xyz', '1 0 0') if axis is not None else '1 0 0')
    norm = np.linalg.norm(a)
    if norm == 0:
        raise ValueError(f'Zero axis: {joint.attrib["name"]}')
    a /= norm
    if kind in ('revolute', 'continuous'):
        x, y, z = a
        K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        T[:3, :3] += np.sin(q)*K + (1-np.cos(q))*(K@K)
    elif kind == 'prismatic':
        T[:3, 3] = q*a
    else:
        raise ValueError(f'Unsupported joint type: {kind}')
    return T


def accessory_of(urdf):
    box = ET.fromstring(urdf).find('link[@name="front_storage_box_link"]')
    if box is None:
        return 'none'
    return 'basket_lid' if box.find('collision[@name="front_storage_box_lid"]') is not None else 'basket'


def inertial_profile_of(urdf):
    """Identify Husky arm and platform mass profiles in the expanded URDF."""
    robot = ET.fromstring(urdf)
    mass = robot.find('link[@name="arm_link_base"]/inertial/mass')
    frame = robot.find('link[@name="top_frame_link"]/inertial/mass')
    if mass is None:
        # Shared Husky without its manipulator: infer from the retained top frame.
        if (frame is not None and robot.find('link[@name="base_forward_link"]') is not None
                and robot.find('link[@name="arm_mount_link"]') is not None):
            value = float(frame.get('value'))
            if np.isclose(value, 3.0, rtol=1e-8, atol=1e-12):
                return 'physical'
            if np.isclose(value, 0.0003, rtol=1e-8, atol=1e-12):
                return 'lightweight'
        return 'unknown'  # generic URDFs are still supported
    value = float(mass.get('value'))
    if np.isclose(value, 0.00027, rtol=1e-8, atol=1e-12):
        if frame is not None and not np.isclose(float(frame.get('value')), 0.0003, rtol=1e-8, atol=1e-12):
            return 'mixed'
        return 'lightweight'
    if np.isclose(value, 2.7, rtol=1e-8, atol=1e-12):
        if frame is not None and not np.isclose(float(frame.get('value')), 3.0, rtol=1e-8, atol=1e-12):
            return 'mixed'
        return 'physical'
    raise ValueError(f'Unrecognized Husky arm base mass: {value} kg; check inertial profile')


def apply_mass_model(urdf, model):
    """Apply offline-only masses and local COM offsets; leave input URDF unchanged."""
    profile = inertial_profile_of(urdf)
    if profile == 'mixed':
        raise ValueError('Mixed URDF already has physical arm masses; omit --mass-model to avoid double scaling')
    if profile == 'physical':
        raise ValueError('Physical URDF already has restored masses; omit --mass-model to avoid double scaling')
    robot = ET.fromstring(urdf)
    links = {e.attrib['name']: e for e in robot.findall('link')}
    applied, absent = [], []

    def set_mass(name, mass, xyz=None):
        mass = float(mass)
        if not np.isfinite(mass) or mass <= 0:
            raise ValueError(f'Invalid positive mass for {name}: {mass}')
        link = links[name]
        inertial = link.find('inertial')
        if inertial is None:
            if xyz is None:
                raise ValueError(f'No inertial origin for {name}; provide com_xyz_m')
            inertial = ET.SubElement(link, 'inertial')
        elem = inertial.find('mass')
        if elem is None:
            elem = ET.SubElement(inertial, 'mass')
        elem.set('value', str(mass))
        if xyz is not None:
            v = np.asarray(xyz, dtype=float)
            if v.shape != (3,) or not np.isfinite(v).all():
                raise ValueError(f'Invalid COM for {name}')
            origin = inertial.find('origin')
            if origin is None:
                origin = ET.SubElement(inertial, 'origin')
            origin.set('xyz', ' '.join(map(str, v)))
        applied.append(name)

    scales = model.get('mass_scales', {})
    overrides = model.get('link_overrides', {})
    if set(scales) & set(overrides):
        raise ValueError('Mass scale and override overlap')
    for name, scale in scales.items():
        if name not in links:
            absent.append(name)
            continue
        old = links[name].find('inertial/mass')
        if old is None:
            raise ValueError(f'Cannot scale missing inertial: {name}')
        set_mass(name, float(old.get('value')) * float(scale))
    for name, entry in overrides.items():
        if name not in links:
            absent.append(name)
            continue
        set_mass(name, entry['mass_kg'], entry.get('com_xyz_m'))
    accessory = accessory_of(urdf)
    if accessory != 'none' and 'basket' in model:
        if 'front_storage_box_link' in scales or 'front_storage_box_link' in overrides:
            raise ValueError('Basket override overlaps a link mass scale or override')
        parts = [model['basket']]
        if accessory == 'basket_lid':
            parts.append(model['lid'])
        masses = np.array([float(part['mass_kg']) for part in parts])
        points = np.array([part['com_xyz_m'] for part in parts], dtype=float)
        if not np.isfinite(masses).all() or (masses <= 0).any() or points.shape != (len(parts), 3) or not np.isfinite(points).all():
            raise ValueError('Invalid basket/lid mass or COM')
        set_mass('front_storage_box_link', masses.sum(), masses @ points / masses.sum())
    payload = model.get('payload', {'mass_kg': 0.0})
    m = float(payload['mass_kg'])
    if not np.isfinite(m) or m < 0:
        raise ValueError('Payload mass must be finite and nonnegative')
    if m > 0:
        parent = payload['link']
        if parent not in links:
            raise ValueError(f'Payload link missing: {parent}')
        name = 'offline_com_payload'
        if name in links:
            raise ValueError('Payload link name already exists')
        links[name] = ET.SubElement(robot, 'link', name=name)
        joint = ET.SubElement(robot, 'joint', name=name+'_joint', type='fixed')
        ET.SubElement(joint, 'parent', link=parent)
        ET.SubElement(joint, 'child', link=name)
        set_mass(name, m, payload['com_xyz_m'])
    return ET.tostring(robot), applied, absent


def calculate(urdf, frame, positions, assume_zero=False):
    root = ET.fromstring(urdf)
    if root.tag != 'robot':
        raise ValueError('Expected expanded URDF with robot root')
    links = {e.attrib['name']: e for e in root.findall('link')}
    joints = {e.attrib['name']: e for e in root.findall('joint')}
    if frame not in links:
        raise ValueError(f'Reference frame {frame!r} is not a URDF link')
    if set(positions)-set(joints):
        raise ValueError(f'Unknown joints: {sorted(set(positions)-set(joints))}')
    fixed_overrides = sorted(n for n in positions if joints[n].get('type') == 'fixed')
    if fixed_overrides:
        raise ValueError(f'Cannot override fixed joint positions: {fixed_overrides}; the URDF encodes the pose')
    if any(not np.isfinite(float(q)) for q in positions.values()):
        raise ValueError('Non-finite joint position')
    child_to_joint = {}
    for name, joint in joints.items():
        child = joint.find('child').attrib['link']
        parent = joint.find('parent').attrib['link']
        if child in child_to_joint or child not in links or parent not in links:
            raise ValueError(f'Invalid URDF tree at joint {name}')
        child_to_joint[child] = (name, parent)
    roots = set(links)-set(child_to_joint)
    if len(roots) != 1:
        raise ValueError(f'Expected one root link, found {sorted(roots)}')
    q_cache, assumed = {}, []

    def position(name, stack=()):
        if name in stack:
            raise ValueError(f'Mimic cycle at {name}')
        if name in q_cache:
            return q_cache[name]
        joint = joints[name]
        mimic = joint.find('mimic')
        if joint.attrib['type'] == 'fixed':
            q = 0.0
        elif mimic is not None:
            q = (float(mimic.get('multiplier', '1')) *
                 position(mimic.attrib['joint'], (*stack, name)) +
                 float(mimic.get('offset', '0')))
            if name in positions and not np.isclose(q, positions[name], atol=1e-8, rtol=0):
                raise ValueError(f'Explicit position disagrees with mimic joint {name}')
        elif name in positions:
            q = float(positions[name])
        elif assume_zero:
            q = 0.0
            assumed.append(name)
        else:
            raise ValueError(f'Missing position for {name}; supply --joint or --assume-zero')
        if not np.isfinite(q):
            raise ValueError(f'Invalid joint position: {name}')
        q_cache[name] = q
        return q

    poses = {next(iter(roots)): np.eye(4)}

    def pose(link, stack=()):
        if link in stack:
            raise ValueError(f'URDF cycle at {link}')
        if link not in poses:
            name, parent = child_to_joint[link]
            joint = joints[name]
            poses[link] = (pose(parent, (*stack, link)) @ transform(joint.find('origin')) @
                           joint_motion(joint, position(name)))
        return poses[link]

    reference = np.linalg.inv(pose(frame))
    rows, no_inertial, zero_mass = [], [], []
    weighted = np.zeros(3)
    total = 0.0
    for name, link in links.items():
        T = reference @ pose(name)
        inertial = link.find('inertial')
        if inertial is None:
            no_inertial.append(name)
            continue
        m = float(inertial.find('mass').attrib['value'])
        if not np.isfinite(m) or m < 0:
            raise ValueError(f'Invalid mass for {name}: {m}')
        if m == 0:
            zero_mass.append(name)
            continue
        xyz = (T @ transform(inertial.find('origin')))[:3, 3]
        total += m
        weighted += m*xyz
        rows.append({'link': name, 'mass_kg': m, 'com_xyz_m': xyz.tolist()})
    if total <= 0 or not np.isfinite(total) or not np.isfinite(weighted).all():
        raise ValueError('No valid positive total mass')
    return {'reference_frame': frame, 'total_mass_kg': total,
            'com_xyz_m': (weighted/total).tolist(),
            'joint_positions_rad_or_m': {n: q for n, q in sorted(q_cache.items())
                                         if joints[n].attrib['type'] != 'fixed'},
            'assumed_zero_joints': sorted(assumed), 'links_without_inertial': no_inertial,
            'zero_mass_links': zero_mass, 'massive_links': rows}


def load_robot_description(path):
    """Accept expanded URDF or a single-node ros2 param dump."""
    raw = path.read_bytes()
    if raw.lstrip().startswith(b'<'):
        return raw
    data = yaml.safe_load(raw)
    matches = []

    def visit(value):
        if isinstance(value, dict):
            params = value.get('ros__parameters')
            if isinstance(params, dict) and 'robot_description' in params:
                matches.append(params['robot_description'])
            for key, child in value.items():
                if key != 'ros__parameters':
                    visit(child)

    visit(data)
    if len(matches) != 1 or not isinstance(matches[0], str):
        raise ValueError('Expected exactly one robot_description parameter in YAML')
    return matches[0].encode('utf-8')


def load_joint_state(path, urdf):
    """Read a single JointState YAML message; mimic positions follow the URDF."""
    messages = [m for m in yaml.safe_load_all(path.read_text()) if m is not None]
    if len(messages) != 1:
        raise ValueError('Expected one JointState message; use ros2 topic echo --once')
    msg = messages[0]
    names, values = msg['name'], msg['position']
    if len(names) != len(values) or len(set(names)) != len(names):
        raise ValueError('JointState names/positions must be aligned and unique')
    joints = {j.attrib['name']: j for j in ET.fromstring(urdf).findall('joint')}
    # Other producers can publish joints not belonging to this model.
    ignored = [n for n in names if n not in joints or joints[n].find('mimic') is not None
               or joints[n].attrib['type'] == 'fixed']
    positions = {n: float(v) for n, v in zip(names, values) if n not in ignored}
    return positions, ignored


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('urdf', type=Path, help='Expanded URDF or robot_state_publisher parameter dump YAML')
    p.add_argument('--frame', default='base_footprint')
    p.add_argument('--joints-yaml', type=Path, help='Joint mapping or frozen pose ROS YAML')
    p.add_argument('--joint-state-yaml', type=Path, help='One ROS JointState YAML message (overrides pose YAML)')
    p.add_argument('--joint', action='append', default=[], metavar='NAME=POSITION')
    p.add_argument('--assume-zero', action='store_true', help='Explicitly allow missing joint positions to be zero')
    p.add_argument('--accessory', choices=['none', 'basket', 'basket_lid'], help='Assert the accessory in the expanded URDF')
    p.add_argument('--mass-model', type=Path, help='Offline overrides for lightweight URDF only; omit for physical URDF')
    p.add_argument('--report-only', action='store_true',
                   help='Write report_custom.yaml only, including intentional mixed inertial profiles')
    p.add_argument('--output-dir', type=Path, required=True)
    args = p.parse_args()
    try:
        raw = load_robot_description(args.urdf)
        positions = {}
        if args.joints_yaml:
            data = yaml.safe_load(args.joints_yaml.read_text())
            if '/**' in data:
                data = data['/**']['ros__parameters']
            elif 'joint_positions' in data:
                data = data['joint_positions']
            positions = {n: float(v) for n, v in data.items() if n != 'publish_rate_hz'}
        ignored = []
        if args.joint_state_yaml:
            snapshot, ignored = load_joint_state(args.joint_state_yaml, raw)
            positions.update(snapshot)
        for item in args.joint:
            n, v = item.split('=', 1)
            positions[n] = float(v)
        accessory = accessory_of(raw)
        if args.accessory and args.accessory != accessory:
            raise ValueError(f'URDF accessory is {accessory}, not {args.accessory}')
        profile = inertial_profile_of(raw)
        if args.report_only and args.mass_model:
            raise ValueError('--report-only calculates the supplied URDF; omit --mass-model')
        if profile == 'mixed' and not args.report_only:
            raise ValueError('Mixed/legacy inertial profile cannot export nominal or physical COM reports; '
                             'use --report-only for an intentional custom model')
        mode = 'physical' if args.mass_model or profile == 'physical' else 'nominal'
        mass_source = 'offline_overrides' if args.mass_model else 'urdf'
        kind = 'unvalidated_physical_estimate' if mode == 'physical' else 'nominal_urdf'
        model_raw = args.mass_model.read_bytes() if args.mass_model else None
        effective, applied, absent = raw, [], []
        if model_raw is not None:
            effective, applied, absent = apply_mass_model(raw, yaml.safe_load(model_raw))
        report = calculate(effective, args.frame, positions, args.assume_zero)
        report.update(top_accessory=accessory, inertial_profile=profile, mass_source=mass_source,
                      mass_model_file=args.mass_model.name if args.mass_model else None,
                      mass_model_sha256=hashlib.sha256(model_raw).hexdigest() if model_raw is not None else None,
                      mass_model_overrides=applied, absent_mass_model_links=absent)
        report.update({'model_kind': 'unvalidated_physical_estimate' if mode == 'physical' else 'nominal_urdf_mass_model',
                       'urdf_sha256': hashlib.sha256(raw).hexdigest(),
                       'input_file': args.urdf.name,
                       'pose_file': args.joints_yaml.name if args.joints_yaml else None,
                       'joint_state_file': args.joint_state_yaml.name if args.joint_state_yaml else None,
                       'ignored_joint_state_names': ignored})
        if args.report_only:
            report['model_kind'] = 'custom_urdf_mass_model'
            args.output_dir.mkdir(parents=True, exist_ok=True)
            path = args.output_dir / 'report_custom.yaml'
            path.write_text(yaml.safe_dump(report, sort_keys=False))
            print(f'Modeled mass: {report["total_mass_kg"]:.6f} kg')
            print(f'COM in {args.frame}: {report["com_xyz_m"]} m')
            print(f'Custom unvalidated mass estimate: {path} (no visualization config written)')
            if report['assumed_zero_joints']:
                print('WARNING: assumed zero: '+', '.join(report['assumed_zero_joints']), file=sys.stderr)
            return
        x, y, z = report['com_xyz_m']
        params = {'/**': {'ros__parameters': {'parent_frame': args.frame,
                   'estimate_valid': True, 'estimate_kind': kind,
                   'inertial_profile': profile, 'mass_source': mass_source,
                   'top_accessory': accessory,
                   'total_mass_kg': report['total_mass_kg'],
                   'com_x': x, 'com_y': y, 'com_z': z}}}
        # Generic URDF calculations remain supported, but must not overwrite
        # a known Husky profile report with an unclassified/legacy model.
        if profile == 'unknown':
            for filename in (f'report_{mode}.yaml', f'center_of_mass_{mode}.yaml'):
                existing = args.output_dir / filename
                if existing.exists():
                    old = yaml.safe_load(existing.read_text())
                    old = old.get('/**', {}).get('ros__parameters', old)
                    if old.get('inertial_profile') in ('lightweight', 'physical'):
                        raise ValueError(f'Unclassified URDF cannot overwrite {existing}')
        args.output_dir.mkdir(parents=True, exist_ok=True)
        for filename, obj in [(f'report_{mode}.yaml', report),
                              (f'center_of_mass_{mode}.yaml', params)]:
            (args.output_dir/filename).write_text(yaml.safe_dump(obj, sort_keys=False))
        print(f'Modeled mass: {report["total_mass_kg"]:.6f} kg')
        print(f'COM in {args.frame}: [{x:.6f}, {y:.6f}, {z:.6f}] m')
        if report['assumed_zero_joints']:
            print('WARNING: assumed zero: '+', '.join(report['assumed_zero_joints']), file=sys.stderr)
        print('Unvalidated mass estimate; omitted and assumed masses may invalidate physical COM.')
        if absent:
            print('WARNING: mass model entries absent from URDF: '+', '.join(absent), file=sys.stderr)
    except (ValueError, KeyError, TypeError, AttributeError, OSError, ET.ParseError, yaml.YAMLError) as exc:
        p.exit(2, f'COM calculation failed: {exc}\n')


if __name__ == '__main__':
    main()
