"""Verify basket selection and entry planning from the operator command."""
from functools import partial
import math
import subprocess
import sys
from unittest.mock import Mock

from ament_index_python.packages import get_package_share_path
from geometry_msgs.msg import Pose, PoseStamped, Quaternion, Vector3
from hsky_sim_interfaces.srv import ObservePickScene
from hsky_pick_place import cli
from hsky_pick_place.geometry import (
    basket_targets, close_position, expected_grasp, pose_at, pose_rotation, transform_pose,
)
from hsky_pick_place.robot import NoCartesianPath, PickPlace
from moveit_msgs.msg import ContactInformation, MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetCartesianPath, GetPositionFK, GetPositionIK, GetStateValidity
import pytest
import rclpy
from rclpy.context import Context
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint


ARM_NAMES = [f'arm_joint{i}' for i in range(1, 7)]


def tabletop_scene():
    return ObservePickScene.Response(
        success=True, cube_pose=pose_at(.48, -.12, .10), cube_size=Vector3(x=.04, y=.04, z=.04),
        table_pose=pose_at(.48, 0., .06), table_size=Vector3(x=.22, y=.5, z=.04))


@pytest.mark.parametrize('backend,release_gap,gripper_offsets', [
    ('gazebo', .008, [0.]),
    ('mujoco', .035, [-.025, .025]),
])
def test_gripper_and_basket_clearance_by_backend(backend, release_gap, gripper_offsets):
    robot = Mock()
    robot.args.backend = backend
    PickPlace.close_gripper(robot, .04)
    commands = [call.args[0] for call in robot.fingers.call_args_list]
    assert commands == pytest.approx([close_position(.04) + offset for offset in gripper_offsets])

    resting, release, lift = basket_targets(.04, .10, backend)
    assert resting == pytest.approx((-.65, .05, -.13032))
    assert release == pytest.approx((-.65, .05, resting[2] + release_gap))
    assert release[2] + lift == pytest.approx(.10)
    assert basket_targets(.04, .30, backend)[2] == .30


@pytest.mark.parametrize('first_ik,cartesian_code,expected,count', [
    (MoveItErrorCodes.NO_IK_SOLUTION, None, 'no collision-free vertical entry', 2),
    (MoveItErrorCodes.ROBOT_STATE_STALE, None, 'basket release IK returned ROBOT_STATE_STALE', 1),
    (MoveItErrorCodes.SUCCESS, MoveItErrorCodes.SUCCESS, 'no collision-free vertical entry', 2),
    (MoveItErrorCodes.SUCCESS, MoveItErrorCodes.TIMED_OUT, 'Cartesian planning returned TIMED_OUT', 1),
])
def test_basket_diagnostic(first_ik, cartesian_code, expected, count):
    client = Mock()
    client.result.side_effect = lambda response, timeout, operation: response
    client.ik.call_async.return_value = GetPositionIK.Response(
        error_code=MoveItErrorCodes(val=first_ik))
    client.solve_tool_pose.side_effect = partial(PickPlace.solve_tool_pose, client)
    client.plan_straight_path.side_effect = partial(PickPlace.plan_straight_path, client)
    if cartesian_code is not None:
        client.cartesian.call_async.return_value = GetCartesianPath.Response(
            fraction=.5, error_code=MoveItErrorCodes(val=cartesian_code))
    with pytest.raises(RuntimeError, match=expected):
        PickPlace.approach_basket(client, Pose(), Pose())
    assert client.ik.call_async.call_count == count
    assert client.cartesian.call_async.call_count == (0 if cartesian_code is None else count)
    client.move_to_arm_joints.assert_not_called()


@pytest.mark.parametrize('joint1,joint6,heading_change', [
    (6.04, -.24, .49),  # Crosses the +2π base limit.
    (-.24, 6.04, .49),  # Same failure on the wrist.
    (6.04, 6.04, .49),
    (6.04, -.24, -.20),  # A legal outer-turn carry retains its original IK.
    (3.13, -3.13, .25),  # Crossing π is well within the xArm limits.
])
def test_pickup_joint_goal_can_continue_straight(joint1, joint6, heading_change):
    client = Mock()
    reply = GetPositionIK.Response(error_code=MoveItErrorCodes(val=MoveItErrorCodes.SUCCESS))
    start = [joint1, .74, -2.35, .0, -1.61, joint6]
    # IK returns the whole robot, in an order chosen by the server.
    reply.solution.joint_state.name = ['gripper_finger_joint', *reversed(ARM_NAMES)]
    reply.solution.joint_state.position = [0., *reversed(start)]
    client.solve_tool_pose.return_value = reply

    def check_carry(_pose, state):
        cube, = state.attached_collision_objects
        assert cube.link_name == 'tool0' and cube.object.primitives[0].dimensions[0] == .04
        assert state.joint_state.name == [*ARM_NAMES, 'gripper_finger_joint']
        assert state.joint_state.position[6] == close_position(.04)
        for i in (0, 5):
            if abs(state.joint_state.position[i] + heading_change) > math.tau:
                raise NoCartesianPath('Cartesian path is incomplete (51.0%)')

    client.check_tabletop_transfer.side_effect = check_carry
    pickup, carry_to = Pose(), Pose()
    selected = PickPlace.plan_pickup_approach(client, pickup, carry_to, .04)
    expected = [math.remainder(p, math.tau) if i in (0, 5) and abs(p + heading_change) > math.tau else p
                for i, p in enumerate(start)]
    assert selected == (ARM_NAMES, expected)
    client.check_tabletop_transfer.assert_called()
    client.move_to_arm_joints.assert_not_called()


@pytest.mark.parametrize('names,angles', [
    (ARM_NAMES[:-1], [0.] * 5),
    (ARM_NAMES, [0.] * 5),
    ([*ARM_NAMES, 'arm_joint1'], [0.] * 7),
    (ARM_NAMES, [0.] * 5 + [math.nan]),
])
def test_invalid_pickup_ik_stops_before_transport(names, angles):
    client = Mock()
    reply = GetPositionIK.Response(error_code=MoveItErrorCodes(val=MoveItErrorCodes.SUCCESS))
    reply.solution.joint_state.name = names
    reply.solution.joint_state.position = angles
    client.solve_tool_pose.return_value = reply
    with pytest.raises(RuntimeError, match='pickup approach IK'):
        PickPlace.plan_pickup_approach(client, Pose(), Pose(), .04)
    client.check_tabletop_transfer.assert_not_called()


@pytest.mark.parametrize('fraction,names,angles', [
    (math.nan, ARM_NAMES, [0.] * 6),
    (1.1, ARM_NAMES, [0.] * 6),
    (1., [*ARM_NAMES[:-1], 'arm_joint1'], [0.] * 6),
    (1., ARM_NAMES, [0.] * 5),
    (1., ARM_NAMES, [0.] * 5 + [math.inf]),
])
def test_invalid_cartesian_path_never_reaches_controller(fraction, names, angles):
    client = Mock()
    client.plan_straight_path.side_effect = partial(PickPlace.plan_straight_path, client)
    path = GetCartesianPath.Response(fraction=fraction, error_code=MoveItErrorCodes(val=MoveItErrorCodes.SUCCESS))
    path.solution.joint_trajectory.joint_names = names
    path.solution.joint_trajectory.points = [JointTrajectoryPoint(positions=angles)]
    client.result.return_value = path
    with pytest.raises(RuntimeError, match='Cartesian'):
        PickPlace.move_straight_to(client, Pose())
    client.action.assert_not_called()


@pytest.mark.parametrize('block_carry', [False, True])
def test_check_the_carried_cube_along_the_placement_approach(block_carry):
    client = Mock()
    client.args.resume_place = client.args.place_in_basket = False
    client.solve_tool_pose.return_value = GetPositionIK.Response(error_code=MoveItErrorCodes(val=1))
    client.check_loaded_pose.side_effect = partial(PickPlace.check_loaded_pose, client)
    client.result.side_effect = lambda response, *_: response
    samples = []

    def contacts(request):
        samples.append(request)
        payload, = request.robot_state.attached_collision_objects
        assert payload.link_name == 'tool0'
        assert list(payload.object.primitives[0].dimensions) == [.04] * 3
        # The same-point transfer may touch the soon-to-be-picked world cube.
        collisions = [ContactInformation(contact_body_1='pick_cube', body_type_1=ContactInformation.WORLD_OBJECT,
                                         contact_body_2='pick_cube', body_type_2=ContactInformation.ROBOT_ATTACHED)]
        if block_carry and len(samples) == 2:
            collisions.append(ContactInformation(contact_body_1='pick_cube', body_type_1=ContactInformation.ROBOT_ATTACHED,
                                                 contact_body_2='shelf', body_type_2=ContactInformation.WORLD_OBJECT))
        return GetStateValidity.Response(valid=False, contacts=collisions)

    client.validity.call_async.side_effect = contacts
    if block_carry:
        with pytest.raises(RuntimeError, match='pick_cube touches shelf'):
            PickPlace.plan_deposit_approach(client, (.48, .12, .10), .04, .10)
        assert len(samples) == 2
    else:
        release, approach = PickPlace.plan_deposit_approach(client, (.48, .12, .10), .04, .10)
        assert approach.position.z - release.position.z == pytest.approx(.10)
        assert len(samples) >= 21
    client.update_scene.assert_not_called()
    client.action.assert_not_called()


@pytest.mark.parametrize('measured_grasp', [False, True])
def test_basket_approach_opens_jaws_along_divider(measured_grasp):
    client = Mock()
    client.args.place_in_basket = True
    client.solve_tool_pose.return_value = GetPositionIK.Response(error_code=MoveItErrorCodes(val=1))
    # Include the 9 mm lateral grasp offset used in the Fortress recovery tests.
    grasp = pose_at(.009 if measured_grasp else 0., 0., -.014)
    target = (-.65, .05, -.10)
    release, above = PickPlace.plan_deposit_approach(
        client, target, .04, .20, grasp if measured_grasp else None)
    for pose, lift in ((release, 0.), (above, .20)):
        rotation = pose_rotation(pose)
        assert abs(rotation.apply([1., 0., 0.])[1]) == pytest.approx(1.)
        assert rotation.apply([0., 0., 1.]) == pytest.approx([0., 0., -1.])
        center = transform_pose(pose, grasp).position
        assert (center.x, center.y, center.z) == pytest.approx((*target[:2], target[2] + lift))


@pytest.mark.parametrize('block_midway', [False, True])
def test_loaded_transfer_checks_between_retimed_points(block_midway):
    client = Mock()
    client.result.side_effect = lambda response, *_: response
    client.check_loaded_pose.side_effect = partial(PickPlace.check_loaded_pose, client)
    client.plan_straight_path.side_effect = partial(PickPlace.plan_straight_path, client)
    start = RobotState(is_diff=True, attached_collision_objects=[expected_grasp(.04)])
    start.joint_state.name = [*ARM_NAMES, 'gripper_finger_joint']
    start.joint_state.position = [0.] * 6 + [close_position(.04)]
    path = GetCartesianPath.Response(fraction=1., error_code=MoveItErrorCodes(val=1))
    path.solution.joint_trajectory.joint_names = list(reversed(ARM_NAMES))
    path.solution.joint_trajectory.points = [JointTrajectoryPoint(positions=[0.] * 5 + [.08])]
    client.cartesian.call_async.return_value = path
    angles = []

    def contacts(query):
        angles.append(query.robot_state.joint_state.position[0])
        carried, = query.robot_state.attached_collision_objects
        assert carried.object.id == 'pick_cube'
        world = 'shelf' if block_midway and .035 < angles[-1] < .045 else 'pick_cube'
        return GetStateValidity.Response(valid=False, contacts=[
            ContactInformation(contact_body_1='pick_cube', body_type_1=ContactInformation.ROBOT_ATTACHED,
                               contact_body_2=world, body_type_2=ContactInformation.WORLD_OBJECT)])

    client.validity.call_async.side_effect = contacts
    if block_midway:
        with pytest.raises(RuntimeError, match='pick_cube touches shelf'):
            PickPlace.check_tabletop_transfer(client, Pose(), start)
    else:
        PickPlace.check_tabletop_transfer(client, Pose(), start)
        assert angles[0] == 0. and angles[-1] == pytest.approx(.08)
    assert max(b - a for a, b in zip(angles, angles[1:])) <= .005001
    assert client.cartesian.call_async.call_args.args[0].jump_threshold == 3.0
    assert start.joint_state.position[0] == 0.


@pytest.mark.parametrize('xy,cube_z,expected_tool_z', [
    ((.48, -.12), .1, .186),     # Closed on the table: lift the entire clearance.
    ((.48, -.12), .15, .186),    # Interrupted halfway up: only finish the lift.
    ((.48, -.12), .2, None),     # Already above the source.
    ((-.65, .05), .10, None),    # At the basket approach; table is elsewhere.
    ((-.65, .05), -.09, .086),   # Below the rim: withdraw vertically inside it.
])
@pytest.mark.parametrize('inverted', [False, True])
def test_basket_resume_clears_the_current_support(xy, cube_z, expected_tool_z, inverted):
    obs = tabletop_scene()
    obs.held = True
    obs.cube_pose = pose_at(*xy, cube_z)
    if inverted:
        obs.table_pose.orientation = Quaternion(x=1., w=0.)
    client = Mock()
    client.args.clearance = .10
    tool = pose_at(*xy, cube_z - .014)
    client.read_link_pose.return_value = tool
    PickPlace.lift_held_cube(client, .086, obs)
    if expected_tool_z is None:
        client.move_straight_to.assert_not_called()
    else:
        client.move_straight_to.assert_called_once()
        target = client.move_straight_to.call_args.args[0].position
        assert (target.x, target.y, target.z) == pytest.approx((*xy, expected_tool_z))


@pytest.mark.parametrize('fault', ['missing link', 'missing pose', 'nonfinite center', 'zero rotation'])
def test_invalid_tool_pose_stops_resume(fault):
    client = Mock()
    pose = PoseStamped(pose=pose_at(.48, -.12, .15))
    if fault == 'nonfinite center':
        pose.pose.position.z = math.nan
    elif fault == 'zero rotation':
        pose.pose.orientation.w = 0.
    client.result.return_value = GetPositionFK.Response(
        error_code=MoveItErrorCodes(val=MoveItErrorCodes.SUCCESS),
        fk_link_names=['arm_link6' if fault == 'missing link' else 'tool0'],
        pose_stamped=[] if fault == 'missing pose' else [pose],
    )
    with pytest.raises(RuntimeError, match='tool0'):
        PickPlace.read_link_pose(client, 'tool0')


def test_resume_cannot_lift_from_a_vertical_support():
    client = Mock()
    client.read_link_pose.return_value = pose_at(.48, -.12, .086)
    observed = tabletop_scene()
    observed.held = True
    observed.table_pose.orientation = Quaternion(y=math.sqrt(.5), w=math.sqrt(.5))
    with pytest.raises(RuntimeError, match='upward-facing support'):
        PickPlace.lift_held_cube(client, .086, observed)
    client.move_straight_to.assert_not_called()


@pytest.mark.parametrize('accessory,divider', [
    ('none', 'true'), ('basket_lid', 'true'), ('basket_lid', 'false'),
    ('basket', 'true'), ('basket', 'false'),
])
def test_only_open_basket_starts_pickup(accessory, divider, monkeypatch, capfd):
    """Read the retained platform model before scene registration or gripper motion."""
    # Publish the same expanded model and QoS as robot_state_publisher, before
    # starting the operator's command (the listener must receive retained data).
    description = get_package_share_path('hsky_description') / 'urdf/hsky_unified.urdf.xacro'
    xml = subprocess.check_output(['xacro', str(description), 'backend:=mujoco', 'use_manipulator_control:=true',
                                   'inertial_profile:=physical', f'top_accessory:={accessory}',
                                   f'front_storage_box_divider:={divider}'], text=True)
    context = Context()
    rclpy.init(args=[], context=context)
    namespace = '/check_' + accessory
    platform = rclpy.create_node('platform', namespace=namespace, context=context)
    publisher = platform.create_publisher(
        String, 'robot_description', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        publisher.publish(String(data=xml))
        monkeypatch.setattr(sys, 'argv', ['pick_place', '--namespace', namespace, '--backend', 'mujoco',
                                          '--pick', '.48', '-.12', '.10', '--place-in-basket'])
        monkeypatch.setattr(PickPlace, 'claim_task', Mock())
        monkeypatch.setattr(PickPlace, 'wait_for_servers', Mock())
        monkeypatch.setattr(PickPlace, 'read_attached_cube', Mock(return_value=None))
        monkeypatch.setattr(PickPlace, 'observe_scene', Mock(return_value=tabletop_scene()))
        monkeypatch.setattr(PickPlace, 'update_scene', Mock())
        monkeypatch.setattr(PickPlace, 'plan_deposit_approach', Mock(return_value=(Pose(), Pose())))
        monkeypatch.setattr(PickPlace, 'plan_pickup_approach', Mock(return_value=([], [])))
        # Stop the test when the first motion would reach the controller.
        monkeypatch.setattr(PickPlace, 'fingers', Mock(side_effect=RuntimeError('test reached pickup')))
        assert cli.main() == 1
        log = capfd.readouterr().err
        if accessory == 'basket':
            PickPlace.update_scene.assert_called_once()
            PickPlace.fingers.assert_called_once_with(0.0)
            assert 'test reached pickup' in log
        else:
            assert 'an open basket is required' in log
            PickPlace.update_scene.assert_not_called()
            PickPlace.fingers.assert_not_called()
    finally:
        platform.destroy_node()
        rclpy.shutdown(context=context)


@pytest.mark.parametrize('failure', ['retreat', 'release_interrupt', 'mujoco_open_interrupt'])
def test_released_cube_is_measured_even_after_failure(failure, monkeypatch, capfd):
    robot = Mock()
    robot.get_logger.return_value = rclpy.logging.get_logger('retreat_test')
    robot.synchronize_pick_scene.return_value = (tabletop_scene(), (.48, -.12, .10), .04, None)
    robot.plan_deposit_approach.return_value = (Pose(), Pose())
    robot.plan_pickup_approach.return_value = ([], [])
    robot.confirm_placement.return_value = (.48, .12, .10)
    robot.confirmed_grasp = None

    def set_grasp(attached):
        robot.confirmed_grasp = attached
        if not attached and failure == 'release_interrupt':
            raise KeyboardInterrupt

    def move_straight_to(_):
        if robot.confirmed_grasp is False:
            assert failure == 'retreat', 'interrupted release must not start the retreat'
            raise RuntimeError('Cartesian path is incomplete')

    robot.set_grasp.side_effect = set_grasp
    robot.move_straight_to.side_effect = move_straight_to
    options = []
    if failure == 'mujoco_open_interrupt':
        options = ['--backend', 'mujoco']
        robot.fingers.side_effect = [None, None, None, KeyboardInterrupt]
        robot.observe_scene.return_value.held = False
    robot.args.backend = 'mujoco' if options else 'gazebo'
    robot.close_gripper = partial(PickPlace.close_gripper, robot)
    robot.open_at_destination = partial(PickPlace.open_at_destination, robot)
    monkeypatch.setattr(cli, 'PickPlace', lambda _: robot)
    monkeypatch.setattr(sys, 'argv', ['pick_place', '--pick', '.48', '-.12', '.10',
                                      '--place', '.48', '.12', '.10', *options])
    assert cli.main() == 1
    log = capfd.readouterr().err
    if failure == 'mujoco_open_interrupt':
        assert 'open gripper at destination: interrupted' in log
        assert 'use --resume-place' not in log
        robot.observe_scene.assert_called_once()
        robot.set_grasp.assert_called_with(attached=False)
    else:
        assert ('retreat: Cartesian path is incomplete' if failure == 'retreat' else 'release cube: interrupted') in log
        assert 'Placement verified' in log
    robot.confirm_placement.assert_called_once_with((.48, .12, .10))
