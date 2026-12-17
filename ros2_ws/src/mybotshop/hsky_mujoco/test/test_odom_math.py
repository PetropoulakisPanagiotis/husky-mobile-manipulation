"""Pure numerical checks (no simulator or ROS graph required)."""

import math

import pytest
from hsky_mujoco.odom_math import world_to_body


def test_yaw():
    s = math.sqrt(0.5)
    assert world_to_body((0., 0., s, s), (0., 2., 0.)) == pytest.approx((2., 0., 0.))


def test_roll_pitch_yaw():
    # Independent construction: world vector = Rz(yaw) Ry(pitch) Rx(roll) v_body.
    roll, pitch, yaw = 0.43, -0.51, 1.13
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    x, y, z = (1.2, -0.7, 0.3)
    y, z = cr*y - sr*z, sr*y + cr*z
    x, z = cp*x + sp*z, -sp*x + cp*z
    x, y = cy*x - sy*y, sy*x + cy*y
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    cy, sy = math.cos(yaw/2), math.sin(yaw/2)
    q = (sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
         cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy)
    assert world_to_body(q, (x, y, z)) == pytest.approx((1.2, -0.7, 0.3))
    assert world_to_body(tuple(-v for v in q), (x, y, z)) == pytest.approx((1.2, -0.7, 0.3))


@pytest.mark.parametrize('q,v', [((0, 0, 0, 0), (1, 0, 0)),
                                  ((0, 0, 0, 1), (float('nan'), 0, 0))])
def test_invalid(q, v):
    with pytest.raises(ValueError):
        world_to_body(q, v)
