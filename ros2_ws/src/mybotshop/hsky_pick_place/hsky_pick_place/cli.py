"""Pick and place an axis-aligned cube specified in arm_link_base (metres)."""

import argparse
import math
import sys

import rclpy
from rclpy.exceptions import InvalidNamespaceException
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from rclpy.validate_namespace import validate_namespace

from hsky_pick_place.geometry import FRAME, basket_targets, check_table_support, tool_pose
from hsky_pick_place.robot import SIMULATORS, PickPlace


def arguments(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    xyz = dict(nargs=3, metavar=('X', 'Y', 'Z'), type=float,
               help='cube center in arm_link_base, metres')
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--pick', **xyz)
    source.add_argument('--resume-place', action='store_true',
                        help='verify the existing grasp and continue carrying the cube')
    destination = parser.add_mutually_exclusive_group(required=True)
    destination.add_argument('--place', **xyz)
    destination.add_argument('--place-in-basket', action='store_true',
                             help='deposit inside the open front storage basket')
    parser.add_argument('--size', type=float,
                        help='cube edge in metres (pickup default: 0.04; resume: measured attachment)')
    parser.add_argument('--clearance', type=float, default=0.10,
                        help='vertical approach and lift distance in metres')
    parser.add_argument('--namespace', default='/husky', help='ROS namespace of the robot')
    parser.add_argument('--backend', choices=SIMULATORS, default='gazebo',
                        help='simulator (default: gazebo)')
    args = parser.parse_args(argv)
    if not all(math.isfinite(v) for v in (*(args.pick or []), *(args.place or []))):
        parser.error('coordinates must be finite')
    if args.size is None and not args.resume_place:
        args.size = 0.04
    if args.size is not None and not 0.02 <= args.size <= 0.10:
        parser.error('--size must be between 0.02 and 0.10 metres')
    if not math.isfinite(args.clearance) or args.clearance <= 0:
        parser.error('--clearance must be positive and finite')
    if not args.namespace:
        parser.error('--namespace cannot be empty')
    if not args.namespace.startswith('/'):
        args.namespace = '/' + args.namespace
    try:
        validate_namespace(args.namespace)
    except InvalidNamespaceException as error:
        parser.error(f'--namespace {args.namespace!r}: {str(error).splitlines()[0]}')
    return args


def main():
    args = arguments(remove_ros_args(sys.argv)[1:])
    robot = None
    stage = 'initialize ROS'
    try:
        # Keep ROS alive while a Ctrl+C is reconciled with the active action.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        robot = PickPlace(args)
        log = robot.get_logger()

        stage = 'claim the robot for this task'
        robot.claim_task()
        log.info('Pick-and-place task acquired')

        stage = 'connect to the robot'
        robot.wait_for_servers()
        log.info('Controllers and planning services ready')

        if args.place_in_basket:
            stage = 'check the basket opening'
            robot.check_open_basket()

        stage = 'synchronize the scene and check the grasp'
        observed, pick_center, cube_size, grasp_pose = robot.synchronize_pick_scene()
        log.info('Existing grasp confirmed' if args.resume_place else 'Pickup center and size confirmed')
        if args.place_in_basket:
            expected_rest_center, release_center, clearance = basket_targets(cube_size, args.clearance, args.backend)
        else:
            stage = 'check destination support'
            check_table_support(observed, args.place)
            expected_rest_center = release_center = tuple(args.place)
            clearance = args.clearance
        stage = 'check destination clearance'
        release_pose, approach_pose = robot.plan_deposit_approach(release_center, cube_size, clearance, grasp_pose)
        log.info(f'Destination checked: release center {release_center} in {FRAME}')

        if args.resume_place:
            stage = 'lift the held cube to transport height'
            robot.lift_held_cube(approach_pose.position.z, observed)
            robot.verify_lift()
            log.info('Existing grasp verified; cube at transport height')
        else:
            pick_pose = tool_pose(pick_center, cube_size)
            above_pick = tool_pose(pick_center, cube_size, args.clearance)

            stage = 'plan pickup and transport'
            pickup_joints = robot.plan_pickup_approach(above_pick, None if args.place_in_basket else approach_pose,
                                                      cube_size)
            log.info('Pickup approach planned' if args.place_in_basket else 'Loaded tabletop transfer checked')

            stage = 'open gripper'
            robot.fingers(0.0)
            log.info('Gripper open')

            stage = 'move above pick'
            robot.move_to_arm_joints(*pickup_joints)
            log.info('Above the pickup point')

            stage = 'lower to cube'
            robot.move_straight_to(pick_pose)
            log.info('Gripper at pickup height')

            stage = 'close gripper'
            robot.close_gripper(cube_size)
            stage = 'attach cube'
            grasp_pose = robot.set_grasp(attached=True)
            log.info('Gripper closed; cube attached')

            stage = 'lift cube'
            robot.move_straight_to(above_pick)
            robot.verify_lift()
            log.info('Cube lifted')

            stage = 'check release with the measured grasp'
            release_pose, approach_pose = robot.plan_deposit_approach(release_center, cube_size, clearance, grasp_pose)
            log.info('Release and approach checked with the measured grasp')

        stage = 'carry cube above destination'
        if args.place_in_basket:
            robot.approach_basket(release_pose, approach_pose)
        else:
            robot.move_straight_to(approach_pose)
        log.info('Cube above destination')

        stage = 'lower cube'
        robot.move_straight_to(release_pose)
        log.info('Cube at release height')

        stage = 'open gripper at destination'
        robot.open_at_destination(expected_rest_center)

        stage = 'release cube'
        release_or_retreat_failed = False
        try:
            robot.set_grasp(attached=False)
            log.info(f'Cube released at requested center {release_center}')

            stage = 'retreat'
            robot.move_straight_to(approach_pose)
            log.info('Gripper clear')
        except (RuntimeError, KeyboardInterrupt) as error:
            if robot.confirmed_grasp is not False:
                raise
            release_or_retreat_failed = True
            log.error(f'{stage}: {str(error) or "interrupted"}; checking the released cube')

        stage = 'verify resting position'
        resting_center = robot.confirm_placement(expected_rest_center)
        position = ', '.join(f'{v:.3f}' for v in resting_center)
        log.info(f'Placement verified: measured center ({position}) in {FRAME}, metres')
        return 1 if release_or_retreat_failed else 0
    except (RuntimeError, KeyboardInterrupt, InvalidNamespaceException) as error:
        message = f'{stage}: {str(error) or "interrupted"}'
        if robot is not None and robot.confirmed_grasp is True:
            message += ('; grasp was active. Once motion has stopped, use --resume-place '
                        'with the corrected destination to verify the grasp and finish placing.')
        if robot is not None:
            robot.get_logger().error(message)
        else:
            print(message, file=sys.stderr)
        return 1
    finally:
        if robot is not None:
            try:
                robot.release_task()
            except (RuntimeError, KeyboardInterrupt) as error:
                robot.get_logger().warning(f'Task release was not acknowledged: {str(error) or "interrupted"}')
            finally:
                robot.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()
