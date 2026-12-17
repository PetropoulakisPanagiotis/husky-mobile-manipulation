"""Offline geometry and configuration contracts for the checked-in world pairs."""

import math
from pathlib import Path
import runpy
import xml.etree.ElementTree as ET

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
CONFIG = yaml.safe_load((ROOT / 'config/worlds.yaml').read_text(encoding='utf-8'))
GENERATED = tuple(CONFIG['worlds'])
# Additional XML pairs and the number of movable objects expected in each.
ADDITIONAL = {
    'large_clutter_dense': 0,
    'large_clutter_open': 0,
    'warehouse_open': 0,
    'open_manipulation_rooms': 12,
    'manipulation_open_lab_50': 18,
    'manipulation_three_zones_50': 24,
    'manipulation_logistics_100': 48,
}
NAMES = GENERATED + tuple(ADDITIONAL)
EXPORT = runpy.run_path(str(ROOT / 'scripts/generate_worlds.py'))


def numbers(value):
    return tuple(map(float, value.split()))


def read_pair(name):
    sdf = ET.parse(ROOT / 'gazebo/worlds' / f'{name}.sdf').getroot()
    mjcf = ET.parse(ROOT / 'mujoco/scenes' / f'{name}.xml').getroot()
    return sdf, mjcf


def test_generated_files_current():
    for path, content in EXPORT['generated_files']():
        assert path.read_text(encoding='utf-8') == content, path


def test_world_inventory():
    assert set(GENERATED).isdisjoint(ADDITIONAL)
    assert {p.stem for p in (ROOT / 'gazebo/worlds').glob('*.sdf')} == set(NAMES)
    assert {p.stem for p in (ROOT / 'mujoco/scenes').glob('*.xml')} == set(NAMES)


@pytest.mark.parametrize('name', NAMES)
def test_matching_geometry_and_contacts(name):
    sdf, mjcf = read_pair(name)
    assert sdf.tag == 'sdf' and sdf.get('version') == '1.8'
    world = sdf.find('world')
    assert world.get('name') == name
    assert world.findtext('physics/max_step_size') == '0.002'
    assert {p.get('name') for p in world.findall('plugin')} == {
        f'ignition::gazebo::systems::{s}' for s in
        ('Physics', 'UserCommands', 'SceneBroadcaster', 'Sensors', 'Imu')}
    assert mjcf.tag == 'mujocoinclude'
    assert [child.tag for child in mjcf] == ['worldbody']
    assert not mjcf.findall('.//include') and not sdf.findall('.//include')
    assert not mjcf.findall('.//joint')
    models = world.findall('model')
    geoms = mjcf.findall('worldbody/geom')
    # Static geoms use world coordinates. Movable boxes have a free body
    # whose position is the box center, with no offset on the child geom.
    moving = {}
    for body in mjcf.findall('worldbody/body'):
        assert body.find('freejoint') is not None
        geom, = body.findall('geom')
        assert geom.get('type') == 'box' and geom.get('pos') is None
        moving[geom.get('name')] = numbers(body.get('pos'))
        geoms.append(geom)
    assert len(moving) == ADDITIONAL.get(name, 0)
    assert len(geoms) == len(mjcf.findall('.//geom'))
    assert len(models) == len(geoms)
    assert len({m.get('name') for m in models}) == len(models)
    assert len({g.get('name') for g in geoms}) == len(geoms)
    by_name = {g.get('name'): g for g in geoms}
    for model in models:
        geom = by_name[model.get('name')]
        dynamic = model.get('name') in moving
        assert model.findtext('static') == ('false' if dynamic else 'true')
        pose = numbers(model.findtext('pose'))
        assert pose[3:] == (0, 0, 0)
        center = moving[model.get('name')] if dynamic else numbers(geom.get('pos'))
        assert pose[:3] == pytest.approx(center)
        if dynamic:
            assert float(model.findtext('link/inertial/mass')) == pytest.approx(float(geom.get('mass')))
        collision = model.find('link/collision')
        shape, = collision.find('geometry')
        visual, = model.find('link/visual/geometry')
        assert ET.tostring(shape) == ET.tostring(visual) or (
            shape.tag == visual.tag and [c.text for c in shape] == [c.text for c in visual])
        assert shape.tag == geom.get('type')
        size = numbers(geom.get('size'))
        if shape.tag == 'box':
            assert numbers(shape.findtext('size')) == pytest.approx(tuple(2*v for v in size))
            if name in GENERATED:
                assert pose[2] == pytest.approx(size[2])
            else:
                assert pose[2] >= size[2]  # Elevated tabletops and loose objects
        elif shape.tag == 'cylinder':
            assert float(shape.findtext('radius')) == pytest.approx(size[0])
            assert float(shape.findtext('length')) == pytest.approx(2*size[1])
            assert pose[2] == pytest.approx(size[1])
        else:
            assert model.get('name') == 'floor' and shape.tag == 'plane'
            assert pose[:3] == (0, 0, 0)
            assert numbers(shape.findtext('normal')) == (0, 0, 1)
        friction = collision.find('surface/friction')
        mu = '1.2' if dynamic else '1.0'
        assert [friction.findtext(f'ode/{key}') for key in ('mu', 'mu2', 'slip1', 'slip2')] == [
            mu, mu, '0.0', '0.0']
        assert friction.findtext('torsional/coefficient') == '1.5'
        assert friction.findtext('torsional/use_patch_radius') == 'true'
        assert friction.findtext('torsional/surface_radius') == '0.04'
        assert friction.findtext('torsional/ode/slip') == '0.0'
        if dynamic:
            assert geom.get('condim') == '4'
            assert numbers(geom.get('friction')) == (1.2, 0.02)
        else:
            assert geom.get('priority') == '1' and geom.get('condim') == '3'
            assert numbers(geom.get('friction')) == (0.6, 0.03, 0.001)


def distance(point, geom):
    x, y = point
    gx, gy, _ = numbers(geom.get('pos'))
    size = numbers(geom.get('size'))
    if geom.get('type') == 'box':
        return math.hypot(max(abs(x-gx)-size[0], 0), max(abs(y-gy)-size[1], 0))
    return max(0, math.hypot(x-gx, y-gy)-size[0])


@pytest.mark.parametrize('name', GENERATED)
def test_reference_route_clearance(name):
    # Sample each segment at <= 1 cm spacing. A distance-to-obstacle function
    # is 1-Lipschitz, so the extra 1 cm also bounds the unsampled intervals.
    _, mjcf = read_pair(name)
    geoms = [g for g in mjcf.findall('worldbody/geom') if g.get('type') != 'plane']
    world = CONFIG['worlds'][name]
    route = world['route']
    assert route[0] == world['start'][:2] == [0, 0]
    assert world['start'][2] == 0
    assert route[-1] == world['goal'][:2]
    radius = CONFIG['clearance_radius']
    xmin, xmax, ymin, ymax = world['bounds']
    for a, b in zip(route, route[1:]):
        n = max(1, math.ceil(math.dist(a, b)/0.01))
        for i in range(n+1):
            p = tuple(u+(v-u)*i/n for u, v in zip(a, b))
            assert xmin+radius <= p[0] <= xmax-radius
            assert ymin+radius <= p[1] <= ymax-radius
            closest = min((distance(p, g), g.get('name')) for g in geoms)
            assert closest[0] >= radius+0.01, (name, p, closest)
