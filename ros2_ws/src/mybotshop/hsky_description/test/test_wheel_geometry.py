"""Verify that the visible tread matches the wheel's cylindrical contact surface."""

import math
from pathlib import Path
import struct
from unittest.mock import patch
from xml.etree import ElementTree as ET

import pytest
import xacro


ROOT = Path(__file__).resolve().parents[1]


def test_tread_matches_contact_cylinder():
    with patch('ament_index_python.packages.get_package_share_directory', return_value=str(ROOT)):
        robot = ET.fromstring(xacro.process_file(str(ROOT / 'urdf/hsky_unified.urdf.xacro')).toxml())

    for axle in ('front', 'rear'):
        for side in ('left', 'right'):
            wheel = robot.find(f"link[@name='{axle}_{side}_wheel_link']")
            visual = wheel.find('visual')
            mesh = visual.find('geometry/mesh')
            scale_x, scale_y, scale_z = map(float, mesh.get('scale', '1 1 1').split())
            stl = ROOT / mesh.get('filename').removeprefix('package://hsky_description/')
            # Binary STL triangles contain a normal, three vertices and a two-byte attribute.
            triangles = struct.iter_unpack('<12x9f2x', stl.read_bytes()[84:])
            radius, min_y, max_y = 0., math.inf, -math.inf
            for triangle in triangles:
                for x, y, z in zip(triangle[::3], triangle[1::3], triangle[2::3]):
                    radius = max(radius, math.hypot(x * scale_x, z * scale_z))
                    min_y = min(min_y, y * scale_y)
                    max_y = max(max_y, y * scale_y)

            collision = wheel.find('collision')
            cylinder = collision.find('geometry/cylinder')
            half_width = float(cylinder.get('length')) / 2
            assert visual.find('origin').get('xyz') == collision.find('origin').get('xyz')
            assert tuple(map(float, collision.find('origin').get('rpy').split())) == pytest.approx(
                (math.pi / 2, 0., 0.))
            assert radius == pytest.approx(float(cylinder.get('radius')), abs=1e-6)
            assert (min_y, max_y) == pytest.approx((-half_width, half_width), abs=1e-6)
