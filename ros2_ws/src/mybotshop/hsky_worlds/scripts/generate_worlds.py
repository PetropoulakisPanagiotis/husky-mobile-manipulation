#!/usr/bin/env python3
"""Offline deterministic exporter; launch uses checked-in XML, not this script."""

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
WALL_COLOR = (0.50, 0.54, 0.58, 1)
BOX_COLOR = (0.68, 0.48, 0.30, 1)
CYL_COLOR = (0.29, 0.47, 0.61, 1)
FLOOR_COLOR = (0.2, 0.25, 0.3, 1)


def fmt(values):
    return ' '.join(f'{v:.10g}' for v in values)


def element(parent, tag, text=None, **attrs):
    node = ET.SubElement(parent, tag, attrs)
    node.text = text
    return node


def load_config():
    return yaml.safe_load((ROOT / 'config/worlds.yaml').read_text(encoding='utf-8'))


def primitives(config, world):
    """Return name, shape, center xyz, full box size or (radius, length), rgba."""
    t, h = config['wall_thickness'], config['wall_height']
    xmin, xmax, ymin, ymax = world['bounds']
    walls = [
        (xmin - t / 2, ymin, xmin - t / 2, ymax),
        (xmax + t / 2, ymin, xmax + t / 2, ymax),
        (xmin - t, ymin - t / 2, xmax + t, ymin - t / 2),
        (xmin - t, ymax + t / 2, xmax + t, ymax + t / 2),
        *world.get('walls', []),
    ]
    result = []
    for i, (x1, y1, x2, y2) in enumerate(walls):
        dx, dy = abs(x2 - x1), abs(y2 - y1)
        if bool(dx) == bool(dy):
            raise ValueError('Walls must be nonzero axis-aligned segments')
        result.append((f'wall_{i + 1:02}', 'box', ((x1+x2)/2, (y1+y2)/2, h/2),
                       (dx or t, dy or t, h), WALL_COLOR))
    for item in world.get('boxes', []):
        result.append((item['name'], 'box', (*item['center'], item['size'][2]/2),
                       tuple(item['size']), BOX_COLOR))
    for item in world.get('cylinders', []):
        result.append((item['name'], 'cylinder', (*item['center'], item['height']/2),
                       (item['radius'], item['height']), CYL_COLOR))
    return result


def sdf_surface(collision):
    # Match hsky_gazebo/worlds/flat.sdf (declared settings, engine-dependent).
    friction = element(element(collision, 'surface'), 'friction')
    torsional = element(friction, 'torsional')
    for key, value in [('coefficient', '1.5'), ('use_patch_radius', 'true'), ('surface_radius', '0.04')]:
        element(torsional, key, value)
    element(element(torsional, 'ode'), 'slip', '0.0')
    ode = element(friction, 'ode')
    for key, value in [('mu', '1.0'), ('mu2', '1.0'), ('slip1', '0.0'), ('slip2', '0.0')]:
        element(ode, key, value)


def sdf_geometry(parent, shape, size):
    geom = element(element(parent, 'geometry'), shape)
    if shape == 'plane':
        element(geom, 'normal', '0 0 1')
        element(geom, 'size', '100 100')
    elif shape == 'box':
        element(geom, 'size', fmt(size))
    else:
        element(geom, 'radius', fmt(size[:1]))
        element(geom, 'length', fmt(size[1:]))


def make_sdf(name, shapes):
    root = ET.Element('sdf', version='1.8')
    world = element(root, 'world', name=name)
    physics = element(world, 'physics', name='physics', type='ignored')
    element(physics, 'max_step_size', '0.002')
    element(physics, 'real_time_factor', '1.0')
    for plugin, system in [('physics', 'Physics'), ('user-commands', 'UserCommands'),
                           ('scene-broadcaster', 'SceneBroadcaster'), ('sensors', 'Sensors'),
                           ('imu', 'Imu')]:
        element(world, 'plugin', filename=f'libignition-gazebo-{plugin}-system.so',
                name=f'ignition::gazebo::systems::{system}')
    sun = element(world, 'light', name='sun', type='directional')
    element(sun, 'pose', '0 0 5 0 0 0')
    element(sun, 'diffuse', '0.9 0.9 0.9 1')
    element(sun, 'direction', '-0.4 0.2 -1')
    for label, shape, center, size, rgba in [('floor', 'plane', (0, 0, 0), (), FLOOR_COLOR), *shapes]:
        model = element(world, 'model', name=label)
        element(model, 'static', 'true')
        element(model, 'pose', fmt((*center, 0, 0, 0)))
        link = element(model, 'link', name='link')
        collision = element(link, 'collision', name='collision')
        sdf_geometry(collision, shape, size)
        sdf_surface(collision)
        visual = element(link, 'visual', name='visual')
        sdf_geometry(visual, shape, size)
        material = element(visual, 'material')
        element(material, 'ambient', fmt(rgba))
        element(material, 'diffuse', fmt(rgba))
    return root


def make_mjcf(shapes):
    # A fragment: robot, timestep, gravity, sensors and actuators belong to bringup.
    root = ET.Element('mujocoinclude')
    world = element(root, 'worldbody')
    for label, shape, center, size, rgba in [('floor', 'plane', (0, 0, 0), (0, 0, 0.1), FLOOR_COLOR), *shapes]:
        if shape == 'box':
            size = tuple(v/2 for v in size)
        elif shape == 'cylinder':
            size = (size[0], size[1]/2)
        element(world, 'geom', name=label, type=shape, pos=fmt(center), size=fmt(size),
                condim='3', priority='1', friction='0.6 0.03 0.001', rgba=fmt(rgba))
    element(world, 'light', name='scene_light', type='directional', pos='0 0 3')
    return root


def serialize(root):
    ET.indent(root, space='  ')
    return '<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(root, encoding='unicode') + '\n'


def generated_files():
    config = load_config()
    for name, world in config['worlds'].items():
        shapes = primitives(config, world)
        yield ROOT / 'gazebo/worlds' / f'{name}.sdf', serialize(make_sdf(name, shapes))
        yield ROOT / 'mujoco/scenes' / f'{name}.xml', serialize(make_mjcf(shapes))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='fail if checked-in XML differs')
    args = parser.parse_args()
    stale = []
    for path, content in generated_files():
        if args.check:
            if not path.is_file() or path.read_text(encoding='utf-8') != content:
                stale.append(str(path))
        else:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(content, encoding='utf-8')
    if stale:
        parser.error('stale generated worlds: ' + ', '.join(stale))


if __name__ == '__main__':
    main()
