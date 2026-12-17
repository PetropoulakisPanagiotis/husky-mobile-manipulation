"""Expand the source model and verify the basket's physical and collision geometry."""

from pathlib import Path
import math
import struct
from unittest.mock import patch
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
import xacro


ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope='module')
def models():
    def source_share(package):
        if package == 'hsky_description':
            return str(ROOT)
        return get_package_share_directory(package)

    with patch('ament_index_python.packages.get_package_share_directory', source_share):
        return {
            storage_box: ET.fromstring(xacro.process_file(
                str(ROOT / 'urdf' / 'hsky_unified.urdf.xacro'),
                mappings={
                    'top_accessory': storage_box,
                    'backend': 'gazebo',
                    'use_control': 'false',
                },
            ).toxml())
            for storage_box in ('none', 'basket', 'basket_lid')
        }


def mesh_bounds(mesh):
    path = ROOT / mesh.get('filename').removeprefix('package://hsky_description/')
    data = path.read_bytes()
    count = struct.unpack_from('<I', data, 80)[0]
    assert len(data) == 84 + count * 50
    vertices = []
    for index in range(count):
        face = struct.unpack_from('<12fH', data, 84 + index * 50)
        vertices.extend((face[3:6], face[6:9], face[9:12]))
    return tuple((min(v[axis] for v in vertices), max(v[axis] for v in vertices))
                 for axis in range(3))


def bounds_in_link(element):
    mesh = element.find('geometry/mesh')
    cylinder = element.find('geometry/cylinder')
    origin = element.find('origin')
    rpy = [float(v) for v in origin.get('rpy', '0 0 0').split()] if origin is not None else [0.] * 3
    if cylinder is not None:
        # Both A200 axle shafts run along the chassis Y axis.
        assert rpy == pytest.approx([math.pi / 2, 0., 0.])
        radius, half_length = float(cylinder.get('radius')), float(cylinder.get('length')) / 2
        bounds = [(-r, r) for r in (radius, half_length, radius)]
    elif mesh is None:
        size = [float(v) for v in element.find('geometry/box').get('size').split()]
        bounds = [(-width / 2, width / 2) for width in size]
    else:
        bounds = mesh_bounds(mesh)
    if origin is None:
        return bounds
    if cylinder is None:
        assert rpy == [0., 0., 0.]
    offset = [float(v) for v in origin.get('xyz', '0 0 0').split()]
    return [(low + xyz, high + xyz) for (low, high), xyz in zip(bounds, offset)]


@pytest.mark.parametrize('storage_box', ['none', 'basket', 'basket_lid'])
def test_accessory_selection_and_connected_tree(models, storage_box):
    robot = models[storage_box]
    names = [link.get('name') for link in robot.findall('link')]
    assert len(names) == len(set(names))
    links = set(names)
    children = []
    for joint in robot.findall('joint'):
        assert joint.find('parent').get('link') in links
        child = joint.find('child').get('link')
        assert child in links
        children.append(child)
    assert len(children) == len(set(children))
    assert len(links - set(children)) == 1
    installed = storage_box != 'none'
    assert ('front_storage_box_link' in links) == installed
    assert ('basket_camera_sensor_link' in links) == installed
    assert 'wrist_camera_sensor_link' in links
    if installed:
        box = robot.find('link[@name="front_storage_box_link"]')
        assert (box.find('visual[@name="front_storage_box_lid"]') is not None) == (
            storage_box == 'basket_lid')


@pytest.mark.parametrize('storage_box', ['basket', 'basket_lid'])
def test_box_bottom_and_open_rim_use_mesh_and_link_origin(models, storage_box):
    robot = models[storage_box]
    joint = robot.find('joint[@name="front_storage_box_joint"]')
    offset = [float(value) for value in joint.find('origin').get('xyz').split()]
    assert offset == pytest.approx([0.4035, 0., 0.26432])
    box = robot.find('link[@name="front_storage_box_link"]')
    bounds = mesh_bounds(box.find('visual/geometry/mesh'))
    assert [bounds[2][0] + offset[2], bounds[2][1] + offset[2]] == pytest.approx(
        [0.104, 0.25432])
    assert bounds[1] == pytest.approx([-0.209, 0.209])
    floor = box.find('collision[@name="front_storage_box_floor"]/geometry/mesh')
    floor_z = mesh_bounds(floor)[2]
    assert [value + offset[2] for value in floor_z] == pytest.approx([0.104, 0.114])


@pytest.mark.parametrize('storage_box', ['basket', 'basket_lid'])
def test_divider_collision_matches_the_installed_mesh(models, storage_box):
    box = models[storage_box].find('link[@name="front_storage_box_link"]')
    visual = box.find('visual[@name="front_storage_box_divider"]')
    bounds = bounds_in_link(visual)
    collision = box.find('collision[@name="front_storage_box_divider_collision"]')
    size = [float(v) for v in collision.find('geometry/box').get('size').split()]
    assert size == pytest.approx([0.010, 0.402, 0.14282])
    for visual_axis, collision_axis in zip(bounds, bounds_in_link(collision)):
        assert collision_axis == pytest.approx(visual_axis)
    assert bounds[0] == pytest.approx([0.0184139, 0.0284139])  # In the transverse groove.
    assert bounds[2][1] == pytest.approx(-0.010)  # Flush with the open rim.


def test_lid_visual_and_collision_meet_the_rim_and_frame_top(models):
    box = models['basket_lid'].find('link[@name="front_storage_box_link"]')
    lid = box.find('visual[@name="front_storage_box_lid"]')
    lid_offset = float(lid.find('origin').get('xyz').split()[2])
    bounds = mesh_bounds(lid.find('geometry/mesh'))
    assert [z + lid_offset + 0.26432 for z in bounds[2]] == pytest.approx(
        [0.25432, 0.26432])
    collision = box.find('collision[@name="front_storage_box_lid"]')
    center = float(collision.find('origin').get('xyz').split()[2]) + 0.26432
    size = [float(value) for value in collision.find('geometry/box').get('size').split()]
    assert size == pytest.approx([0.363, 0.418, 0.010])
    assert [center - size[2] / 2, center + size[2] / 2] == pytest.approx(
        [0.25432, 0.26432])


def test_separate_collision_panels_leave_usable_basket_interior(models):
    box = models['basket'].find('link[@name="front_storage_box_link"]')
    panels = box.findall('collision')
    assert {panel.get('name') for panel in panels} == {
        'front_storage_box_left_wall', 'front_storage_box_right_wall',
        'front_storage_box_front_wall', 'front_storage_box_rear_wall',
        'front_storage_box_floor', 'front_storage_box_divider_collision',
    }
    interior = [0.50 - 0.4035, 0., 0.20 - 0.26432]
    for panel in panels:
        bounds = bounds_in_link(panel)
        assert any(point < low or point > high
                   for point, (low, high) in zip(interior, bounds))


def test_chassis_and_frame_do_not_fill_the_basket_bay(models):
    robot = models['basket']
    point = [0.50, 0., 0.20]  # Inside the usable basket, in base_link.
    for link_name, offset in (
        ('base_body_link', [0., 0., 0.]),
        ('top_frame_link', [0.179, 0., 0.22432]),
    ):
        link = robot.find(f'link[@name="{link_name}"]')
        for collision in link.findall('collision'):
            bounds = bounds_in_link(collision)
            local = [point[i] - offset[i] for i in range(3)]
            assert any(value < low or value > high
                       for value, (low, high) in zip(local, bounds)), collision.get('name')


def test_chassis_leaves_space_behind_the_bumpers_and_between_the_axles(models):
    collisions = models['basket'].findall("link[@name='base_body_link']/collision")
    bounds = [bounds_in_link(c) for c in collisions]
    for point in ((0.45, 0., 0.06), (-0.45, 0., 0.06), (0., 0.25, 0.06)):
        assert all(any(value < low or value > high for value, (low, high) in zip(point, box))
                   for box in bounds)


def test_removed_accessory_interface_is_absent():
    for directory in ('urdf', 'launch'):
        for path in (ROOT / directory).rglob('*'):
            if path.suffix in ('.xacro', '.py'):
                assert 'timber_plate' not in path.read_text(), path


@pytest.mark.parametrize('profile', ['physical', 'lightweight'])
@pytest.mark.parametrize('accessory', ['basket', 'basket_lid'])
@pytest.mark.parametrize('divider', ['true', 'false'])
def test_fixed_basket_inertials(profile, accessory, divider):
    def source_share(package):
        return str(ROOT) if package == 'hsky_description' else get_package_share_directory(package)

    with patch('ament_index_python.packages.get_package_share_directory', source_share):
        robot = ET.fromstring(xacro.process_file(
            str(ROOT / 'urdf/hsky_unified.urdf.xacro'), mappings={
                'backend': 'gazebo', 'use_control': 'false', 'inertial_profile': profile,
                'top_accessory': accessory, 'front_storage_box_divider': divider,
            }).toxml())
    mount = robot.find('joint[@name="front_storage_box_joint"]')
    assert mount.get('type') == 'fixed'
    assert mount.find('parent').get('link') == 'base_link'
    assert mount.find('child').get('link') == 'front_storage_box_link'
    inertial = robot.find('link[@name="front_storage_box_link"]/inertial')
    mass = 2.0 if divider == 'true' else 1.67365790214
    mass += 0.5 if accessory == 'basket_lid' else 0.0
    scale = 1.0 if profile == 'physical' else 1e-4
    assert float(inertial.find('mass').get('value')) == pytest.approx(mass * scale)
    x, y, z = map(float, inertial.find('origin').get('xyz').split())
    assert -0.1795 < x < 0.1835 and y == 0 and -0.16032 < z < 0
    tensor = inertial.find('inertia')
    a, b, c, d = (float(tensor.get(k)) for k in ('ixx', 'iyy', 'izz', 'ixz'))
    assert a > 0 and b > 0 and c > 0 and a * c > d * d
    # Principal moments of the symmetric x-z block and the y axis.
    spread = math.hypot(a - c, 2 * d)
    eig = [(a + c - spread) / 2, b, (a + c + spread) / 2]
    assert min(eig) > 0 and 2 * max(eig) <= sum(eig) + 1e-12
