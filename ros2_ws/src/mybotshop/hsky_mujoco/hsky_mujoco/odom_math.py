"""MuJoCo free-joint velocity convention, independent of ROS."""

import math


def world_to_body(quaternion, vector):
    """Apply R(q)^T to a world vector; quaternion is ROS xyzw (body to world)."""
    norm = math.hypot(*quaternion)
    if not math.isfinite(norm) or norm < 1e-12 or not all(map(math.isfinite, vector)):
        raise ValueError('Invalid free-joint quaternion or linear velocity')
    x, y, z, w = (v / norm for v in quaternion)
    vx, vy, vz = vector
    return (
        (1 - 2 * (y*y + z*z)) * vx + 2 * (x*y + z*w) * vy + 2 * (x*z - y*w) * vz,
        2 * (x*y - z*w) * vx + (1 - 2 * (x*x + z*z)) * vy + 2 * (y*z + x*w) * vz,
        2 * (x*z + y*w) * vx + 2 * (y*z - x*w) * vy + (1 - 2 * (x*x + y*y)) * vz,
    )
