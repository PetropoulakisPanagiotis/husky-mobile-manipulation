"""Cube, gripper and support geometry in arm_link_base. Lengths are metres."""

import math

from geometry_msgs.msg import Point, Pose, Quaternion
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject
from scipy.spatial.transform import Rotation
from shape_msgs.msg import SolidPrimitive


FRAME = 'arm_link_base'
TOOL = 'tool0'
CUBE = 'pick_cube'
TABLE = 'pick_table'
TOOL_ANGLE_TOLERANCE = 0.015
POSITION_TOLERANCE = 0.005  # Metres, for verifying requested object centers.
TABLE_CONTACT_ALLOWANCE = 0.003  # Lower only the planning surface to allow contact.
# The deep end of the front trapezoid basket, in arm_link_base. The floor
# lies below the arm mount and extends farthest toward the vehicle nose.
BASKET_XY = (-0.65, 0.05)
BASKET_FLOOR_Z = -0.15032
BASKET_RELEASE_BOTTOM_Z = BASKET_FLOOR_Z + 0.008
MUJOCO_BASKET_RELEASE_BOTTOM_Z = BASKET_FLOOR_Z + 0.035
BASKET_APPROACH_BOTTOM_Z = 0.08
FINGER_LINKS = [
    'gripper_' + side + '_' + part
    for side in ('left', 'right')
    for part in ('inner_finger_pad', 'inner_finger', 'outer_finger', 'inner_knuckle', 'outer_knuckle')
]


def pose_at(x, y, z):
    return Pose(position=Point(x=x, y=y, z=z), orientation=Quaternion(w=1.0))


def tool_pose(center, size, lift=0.0, grasp_pose=None, *, yaw=0.0):
    pose = pose_at(center[0], center[1], center[2] + lift)
    # Rotate about vertical with tool +Z pointing down.
    pose.orientation = Quaternion(x=math.cos(yaw / 2), y=math.sin(yaw / 2), w=0.0)
    if grasp_pose is None:
        # tool0 is beyond the finger pads. Keep it just above the bottom of the cube.
        pose.position.z += 0.006 - size / 2
        return pose

    # The operator specifies a center. All 24 axis-aligned orientations of
    # a cube occupy the same space. Use the one nearest the normal grasp so
    # a cube with a reversed local X axis does not cause a half-turn.
    tool_rotation = pose_rotation(pose)
    candidates = Rotation.create_group('O') * pose_rotation(grasp_pose).inv()
    angles = (tool_rotation.inv() * candidates).magnitude()
    nearest = angles.argmin()
    # Keep the nominal vertical tool orientation when the measured tilt is
    # already within the arm's orientation tolerance.
    if angles[nearest] > TOOL_ANGLE_TOLERANCE:
        tool_rotation = candidates[nearest]
    offset = tool_rotation.apply([grasp_pose.position.x, grasp_pose.position.y,
                                  grasp_pose.position.z])
    pose.position.x -= offset[0]
    pose.position.y -= offset[1]
    pose.position.z -= offset[2]
    x, y, z, w = tool_rotation.as_quat()
    pose.orientation = Quaternion(x=x, y=y, z=z, w=w)
    return pose


def validate_pose(pose, name):
    center = pose.position
    if not all(math.isfinite(v) for v in (center.x, center.y, center.z)):
        raise RuntimeError(f'Invalid {name} center')
    q = pose.orientation
    if not math.isclose(math.hypot(q.x, q.y, q.z, q.w), 1.0, abs_tol=1e-4):
        raise RuntimeError(f'Invalid {name} orientation')


def box_pose_and_size(obj):
    """MoveIt stores the box center relative to the collision object's origin."""
    if (len(obj.primitives) != 1 or len(obj.primitive_poses) != 1 or
            obj.primitives[0].type != SolidPrimitive.BOX or obj.meshes or obj.planes):
        raise RuntimeError(f'Expected a single box for {obj.id}')
    edges = obj.primitives[0].dimensions
    if len(edges) != 3 or not all(math.isfinite(v) and v > 0 for v in edges):
        raise RuntimeError(f'Invalid {obj.id} dimensions')
    validate_pose(obj.pose, obj.id)
    validate_pose(obj.primitive_poses[0], obj.id)
    return transform_pose(obj.pose, obj.primitive_poses[0]), edges


def measure_grasp(attached, requested_size):
    if attached.object.header.frame_id != TOOL:
        raise RuntimeError(f'Expected the attached cube in {TOOL}')
    grasp_pose, edges = box_pose_and_size(attached.object)
    if max(edges) - min(edges) > 1e-5:
        raise RuntimeError('The attached shape is not a cube')
    cube_size = edges[0]
    if requested_size is not None and abs(requested_size - cube_size) > 1e-5:
        raise RuntimeError(f'--size {requested_size:g} differs from the attached cube {cube_size:g}')
    return cube_size, grasp_pose


def close_position(width):
    # Inverse of the 2F-140 URDF's pad-to-pad gap (m) as a function of
    # gripper_finger_joint (rad). Command ~1 mm inside contact.
    return 0.70281 - math.asin((width - 0.001 + 0.000739) / 0.20)


def box(name, pose, dimensions):
    obj = CollisionObject(id=name, operation=CollisionObject.ADD)
    obj.header.frame_id = FRAME
    obj.pose = pose
    obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=dimensions)]
    obj.primitive_poses = [pose_at(0., 0., 0.)]
    return obj


def validate_observation(observation):
    """Reject invalid simulator geometry before planning, attachment or release checks."""
    for name, pose, size in (
        ('cube', observation.cube_pose, observation.cube_size),
        ('table', observation.table_pose, observation.table_size),
    ):
        validate_pose(pose, name)
        if not all(math.isfinite(v) and v > 0 for v in (size.x, size.y, size.z)):
            raise RuntimeError(f'Invalid {name} dimensions in pick scene')
    if observation.table_size.z <= TABLE_CONTACT_ALLOWANCE:
        raise RuntimeError('Invalid table thickness for the MoveIt contact allowance')


def observed_table(observation):
    """Keep the table bottom fixed, even if its model has a downward local Z axis."""
    table = observation.table_pose
    size = observation.table_size
    upward = pose_rotation(table).as_matrix()[2, 2]
    offset = -math.copysign(TABLE_CONTACT_ALLOWANCE / 2, upward)
    pose = transform_pose(table, pose_at(0., 0., offset))
    return box(TABLE, pose, [size.x, size.y, size.z - TABLE_CONTACT_ALLOWANCE])


def observed_cube(observation):
    edges = observation.cube_size
    return box(CUBE, observation.cube_pose, [edges.x, edges.y, edges.z])


def expected_grasp(cube_size):
    # With tool +Z down, the nominal center offset in tool coordinates
    # equals the tool height for a cube centered at the origin.
    offset = tool_pose((0., 0., 0.), cube_size).position.z
    cube = box(CUBE, pose_at(0., 0., offset), [cube_size] * 3)
    cube.header.frame_id = TOOL
    return AttachedCollisionObject(link_name=TOOL, object=cube, touch_links=FINGER_LINKS)


def pose_rotation(pose):
    q = pose.orientation
    return Rotation.from_quat([q.x, q.y, q.z, q.w])


def transform_pose(frame, pose, *, inverse=False):
    """Apply a frame transform, or express a pose relative to that frame."""
    rotation = pose_rotation(frame)
    origin = (frame.position.x, frame.position.y, frame.position.z)
    position = (pose.position.x, pose.position.y, pose.position.z)
    if inverse:
        rotation = rotation.inv()
        xyz = rotation.apply([p - o for p, o in zip(position, origin)])
    else:
        xyz = rotation.apply(position) + origin
    result = pose_at(*xyz)
    x, y, z, w = (rotation * pose_rotation(pose)).as_quat()
    result.orientation = Quaternion(x=x, y=y, z=z, w=w)
    return result


def table_coordinates(table, cube_edges, center, cube_rotation=None):
    rotation = pose_rotation(table).inv()
    x, y, z = rotation.apply([center[0] - table.position.x, center[1] - table.position.y,
                              center[2] - table.position.z])
    relative = rotation if cube_rotation is None else rotation * cube_rotation
    half_cube = abs(relative.as_matrix()) @ cube_edges / 2
    upward = rotation.as_matrix()[2, 2]
    if upward < 0:
        z = -z  # A box can be modeled with its local Z pointing toward the floor.
    return x, y, z, half_cube, abs(upward)


def check_table_support(observed, center):
    edges = observed.cube_size
    x, y, z, half_cube, _ = table_coordinates(observed.table_pose, [edges.x, edges.y, edges.z], center)
    size = observed.table_size
    if (abs(x) + half_cube[0] > size.x / 2 + 1e-5 or
            abs(y) + half_cube[1] > size.y / 2 + 1e-5 or
            abs(z - size.z / 2 - half_cube[2]) > POSITION_TOLERANCE):
        raise RuntimeError('Requested center does not rest on the tabletop with full support')


def basket_targets(cube_size, clearance, backend):
    """Distinguish the release pose above the basket floor from the final resting pose."""
    # The simulated MuJoCo pads need extra room to open inside the tapered walls.
    release_bottom = MUJOCO_BASKET_RELEASE_BOTTOM_Z if backend == 'mujoco' else BASKET_RELEASE_BOTTOM_Z
    resting = (*BASKET_XY, BASKET_FLOOR_Z + cube_size / 2)
    release = (*BASKET_XY, release_bottom + cube_size / 2)
    return resting, release, max(clearance, BASKET_APPROACH_BOTTOM_Z - release_bottom)
