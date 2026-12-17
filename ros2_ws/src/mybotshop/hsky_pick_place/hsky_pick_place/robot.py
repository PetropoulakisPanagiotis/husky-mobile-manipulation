"""ROS clients for task ownership, MoveIt planning and verified grasp operations."""

import math
import time
import uuid
import xml.etree.ElementTree as ET

import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from control_msgs.action import GripperCommand
from hsky_moveit_config.srv import ClaimPickTask
from hsky_sim_interfaces.srv import ObservePickScene
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    AttachedCollisionObject, CollisionObject, Constraints, ContactInformation, JointConstraint, MoveItErrorCodes,
    PlanningScene, PlanningSceneComponents, RobotState,
)
from moveit_msgs.srv import (
    ApplyPlanningScene, GetCartesianPath, GetPlanningScene, GetPositionFK, GetPositionIK, GetStateValidity,
)
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.wait_for_message import wait_for_message
from std_msgs.msg import String
from std_srvs.srv import SetBool
from unique_identifier_msgs.msg import UUID

from hsky_pick_place.geometry import (
    CUBE, FINGER_LINKS, FRAME, POSITION_TOLERANCE, TABLE_CONTACT_ALLOWANCE, TOOL,
    close_position, expected_grasp, measure_grasp, observed_cube, observed_table,
    pose_at, pose_rotation, table_coordinates, tool_pose, validate_observation, validate_pose,
)


SIMULATORS = ('gazebo', 'mujoco')
GROUP = 'arm'
ARM_JOINTS = tuple(f'arm_joint{i}' for i in range(1, 7))
SPEED = 0.20
GRIPPER_CONTACT_TOLERANCE = 0.025  # Finger joint radians around the requested closure.
MUJOCO_GRIPPER_PRELOAD = 0.025  # Additional closure in radians to maintain pad force.
GOAL_ACK_TIMEOUT = 8.0
CANCEL_TIMEOUT = 5.0
CARTESIAN_STEP = 0.005
PREVIEW_JOINT_STEP = 0.005  # Radians of total arm-joint travel between collision checks.


class ReplyTimeout(RuntimeError):
    """The robot did not answer a request before its deadline."""


class GraspRejected(RuntimeError):
    """The physics plugin explicitly rejected the requested link operation."""


class NoCartesianPath(RuntimeError):
    """This candidate has no complete collision-free Cartesian path."""


class ActionAborted(RuntimeError):
    def __init__(self, name, result):
        super().__init__(f'{name} aborted')
        self.result = result


def scene_diff():
    scene = PlanningScene(is_diff=True)
    scene.robot_state.is_diff = True
    return scene


def release_ik_seeds(for_basket):
    if for_basket:
        # Start with the elbow configuration that clears the Ouster mast.
        state = RobotState(is_diff=True)
        state.joint_state.name = list(ARM_JOINTS)
        state.joint_state.position = [3.065, .995, -1.843, 0., .848, -3.218]
        yield state
    yield RobotState(is_diff=True)  # Seed from the live joint state.


def check_moveit(code, stage='MoveIt'):
    if code.val != MoveItErrorCodes.SUCCESS:
        description = next((key for key in dir(MoveItErrorCodes) if key.isupper()
                            and getattr(MoveItErrorCodes, key) == code.val), str(code.val))
        raise RuntimeError(f'{stage} returned {description} ({code.val})')


class PickPlace(Node):
    def __init__(self, args):
        if args.backend not in SIMULATORS:
            raise RuntimeError(f'Unsupported simulator: {args.backend}')
        super().__init__('pick_place', namespace=args.namespace)
        self.args = args
        self.confirmed_grasp = None
        self.task_session = None
        self.move = (ActionClient(self, MoveGroup, 'move_action')
                     if args.pick is not None or args.place_in_basket else None)
        self.execute = ActionClient(self, ExecuteTrajectory, 'execute_trajectory')
        self.gripper = ActionClient(self, GripperCommand, 'gripper_controller/gripper_cmd')
        self.cartesian = self.create_client(GetCartesianPath, 'compute_cartesian_path')
        self.ik = self.create_client(GetPositionIK, 'compute_ik')
        self.validity = self.create_client(GetStateValidity, 'check_state_validity')
        self.fk = self.create_client(GetPositionFK, 'compute_fk') if args.resume_place else None
        self.apply_scene = self.create_client(ApplyPlanningScene, 'apply_planning_scene')
        self.get_scene = self.create_client(GetPlanningScene, 'get_planning_scene')
        if args.backend == 'gazebo':
            try:
                from hsky_gazebo.srv import LinkCmd
            except ImportError as error:
                raise RuntimeError(
                    'Build and source hsky_gazebo for the default backend, or select --backend mujoco.'
                ) from error
            self.link = self.create_client(LinkCmd, 'link_cmd_srv')
            self.observer = self.create_client(ObservePickScene, 'observe_pick_scene')
        else:
            self.observer = self.create_client(ObservePickScene, 'pick_scene/observe')
            self.link = self.create_client(SetBool, 'pick_scene/grasp')

    # Task ownership and server discovery
    def claim_task(self):
        self.task_owner = self.create_client(ClaimPickTask, 'claim_pick_task')
        if not self.task_owner.wait_for_service(timeout_sec=ClaimPickTask.Request.DISCOVERY_WINDOW_S):
            raise RuntimeError(f'{self.task_owner.srv_name} unavailable; start the robot MoveIt launch')
        self.task_session = uuid.uuid4().hex
        self.create_publisher(String, ClaimPickTask.Request.SESSION_PREFIX + self.task_session, 1)
        request = ClaimPickTask.Request(session=self.task_session)
        # The dead server can remain discoverable for a full participant lease.
        # Allow its replacement to finish its discovery window and answer.
        deadline = time.monotonic() + request.DISCOVERY_WINDOW_S + 5
        reply = None
        while time.monotonic() < deadline:
            # A request can reach the old server as the arbiter restarts.
            # Claiming again with the same live session is idempotent.
            pending = self.task_owner.call_async(request)
            try:
                reply = self.result(pending, 1., 'claim pick task')
            except ReplyTimeout:
                self.task_owner.remove_pending_request(pending)
                continue
            if reply.status == reply.GRANTED:
                return
            if reply.status == reply.BUSY:
                self.task_session = None
                raise RuntimeError('Another pick-and-place task is active on this robot')
            time.sleep(.1)
        if reply is None:
            raise RuntimeError(f'{self.task_owner.srv_name} did not answer the task claim')
        raise RuntimeError('The robot could not discover the pick task session')

    def release_task(self):
        if self.task_session is None:
            return
        if self.task_owner.service_is_ready():
            request = ClaimPickTask.Request(session=self.task_session, release=True)
            self.result(self.task_owner.call_async(request), 2, 'release pick task')
        # If the service disappeared, destruction of this node's publisher
        # lets the next arbiter reclaim the recorded session after discovery.
        self.task_session = None

    def wait_for_servers(self):
        for client in (self.execute, self.gripper, self.move):
            if client is not None and not client.wait_for_server(timeout_sec=20):
                raise RuntimeError(f'{client._action_name} action unavailable in {self.get_namespace()}')
        services = (self.cartesian, self.apply_scene, self.get_scene, self.ik, self.validity,
                    self.fk, self.link, self.observer)
        for service in services:
            if service is not None and not service.wait_for_service(timeout_sec=20):
                raise RuntimeError(f'{service.srv_name} service unavailable')

    # ROS replies, action feedback and cancellation
    def result(self, future, timeout, operation='request'):
        # Return to Python regularly so Ctrl+C can cancel a silent controller.
        deadline = time.monotonic() + timeout
        while not future.done():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise ReplyTimeout(f'{operation}: no response after {timeout} s')
            self.receive_feedback(min(.1, remaining))
        return future.result()

    def receive_feedback(self, timeout):
        try:
            rclpy.spin_once(self, timeout_sec=timeout)
        except SystemError as error:
            # Humble's C message conversion can wrap Ctrl+C while taking
            # a response. Keep the normal cancellation and grasp recovery.
            if isinstance(error.__cause__, KeyboardInterrupt):
                raise error.__cause__ from None
            raise

    def action(self, client, goal, timeout):
        goal_uuid = uuid.uuid4()
        goal_id = UUID(uuid=list(goal_uuid.bytes))
        action_name = self.resolve_topic_name(client._action_name)
        acceptance = None
        try:
            acceptance = client.send_goal_async(goal, goal_uuid=goal_id)
            handle = self.result(acceptance, GOAL_ACK_TIMEOUT, 'goal acknowledgement')
            if handle.accepted:
                result = handle.get_result_async()
                response = self.result(result, timeout, 'action result')
        except (RuntimeError, KeyboardInterrupt) as error:
            goal_label = f'{action_name} goal {goal_uuid}'
            try:
                terminal = self.cancel_action(client, action_name, goal_id, acceptance)
            except (RuntimeError, KeyboardInterrupt) as cancel_error:
                raise RuntimeError(f'{goal_label}: execution state unknown after cancellation '
                                   f'attempt ({str(cancel_error) or "interrupted"}); '
                                   f'check {action_name}/_action/status') from error
            raise RuntimeError(f'{goal_label}: {str(error) or "interrupted"}; {terminal}') from error
        if not handle.accepted:
            raise RuntimeError(f'{action_name} goal rejected')
        if hasattr(response.result, 'error_code'):
            check_moveit(response.result.error_code)
        if response.status == GoalStatus.STATUS_ABORTED:
            raise ActionAborted(action_name, response.result)
        if response.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'{client._action_name} ended with status {response.status}')
        return response.result

    def cancel_action(self, client, action_name, goal_id, acceptance):
        # The command may have reached the controller even if SIGINT interrupted
        # send_goal_async before Python could save its future.
        get_result = client._action_type.Impl.GetResultService
        cancel_service = self.create_client(CancelGoal, f'{action_name}/_action/cancel_goal')
        result_service = self.create_client(get_result, f'{action_name}/_action/get_result')
        cancel = CancelGoal.Request()
        cancel.goal_info.goal_id = goal_id
        query = get_result.Request(goal_id=goal_id)
        deadline = time.monotonic() + CANCEL_TIMEOUT
        try:
            cancel_reply = None
            result = None
            next_attempt = 0.
            while time.monotonic() < deadline:
                if acceptance is not None and acceptance.done() and not acceptance.result().accepted:
                    return 'server rejected the goal'
                if time.monotonic() >= next_attempt:
                    if cancel_reply is None and cancel_service.service_is_ready():
                        cancel_reply = cancel_service.call_async(cancel)
                    if result is None and result_service.service_is_ready():
                        result = result_service.call_async(query)
                    next_attempt = time.monotonic() + .1
                self.receive_feedback(.05)
                if result is not None and result.done():
                    status = result.result().status
                    terminal = {
                        GoalStatus.STATUS_CANCELED: 'CANCELED',
                        GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
                        GoalStatus.STATUS_ABORTED: 'ABORTED',
                    }.get(status)
                    if terminal:
                        return f'server confirmed terminal status {terminal}'
                    # A result query can beat the controller's goal acceptance.
                    result = None
                if cancel_reply is not None and cancel_reply.done():
                    if cancel_reply.result().return_code == CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID:
                        cancel_reply = None
            raise RuntimeError('no confirmed terminal result')
        finally:
            self.destroy_client(result_service)
            self.destroy_client(cancel_service)

    # Planning scene and observations
    def update_scene(self, scene):
        reply = self.result(self.apply_scene.call_async(ApplyPlanningScene.Request(scene=scene)), 5)
        if not reply.success:
            raise RuntimeError('MoveIt rejected the planning scene update')

    def read_attached_cube(self):
        query = GetPlanningScene.Request()
        query.components.components = PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        pending = self.get_scene.call_async(query)
        try:
            reply = self.result(pending, 2, 'read MoveIt attachment')
        except ReplyTimeout:
            # Fast DDS can discover the service before its return channel. A
            # fresh CLI can repeat this read without changing the robot state.
            self.get_scene.remove_pending_request(pending)
            reply = self.result(self.get_scene.call_async(query), 5, 'read MoveIt attachment')
        for attachment in reply.scene.robot_state.attached_collision_objects:
            if attachment.object.id == CUBE:
                if attachment.link_name != TOOL:
                    raise RuntimeError(f'{CUBE} is attached to {attachment.link_name}, expected {TOOL}')
                return attachment
        return None

    def observe_scene(self):
        observation = self.result(self.observer.call_async(ObservePickScene.Request()), 5)
        if not observation.success:
            raise RuntimeError(f'Cannot observe pick scene: {observation.message}')
        validate_observation(observation)
        return observation

    def check_open_basket(self):
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        received, msg = wait_for_message(String, self, 'robot_description',
                                         qos_profile=qos, time_to_wait=5)
        if not received:
            raise RuntimeError('robot_description unavailable; cannot locate basket')
        basket = ET.fromstring(msg.data).find("link[@name='front_storage_box_link']")
        if basket is None or basket.find("collision[@name='front_storage_box_lid']") is not None:
            raise RuntimeError('an open basket is required; launch with top_accessory:=basket')

    def synchronize_pick_scene(self):
        """Confirm the current grasp before adding the measured table and free cube to MoveIt."""
        args = self.args
        self.confirmed_grasp = None
        attachment = self.read_attached_cube()
        held = attachment is not None
        observed = self.observe_scene()
        if observed.held != held:
            raise RuntimeError('Simulator grasp and MoveIt attachment disagree; inspect the robot before moving')

        self.confirmed_grasp = held
        if held != args.resume_place:
            raise RuntimeError('Cube already held' if held else 'Cannot resume: the cube is not held')
        cube_size, grasp_pose = args.size, None
        if held:
            cube_size, grasp_pose = measure_grasp(attachment, args.size)

        scene = scene_diff()
        cube = observed_cube(observed)
        scene.world.collision_objects = [observed_table(observed)]
        if not held:
            scene.world.collision_objects.append(cube)
        self.update_scene(scene)

        # Keep the actual scene even when the requested size or location is wrong.
        edges = cube.primitives[0].dimensions
        if any(abs(edge - cube_size) > 1e-5 for edge in edges):
            raise RuntimeError(f'Cube size {cube_size:g} differs from the observed cube {list(edges)}')
        if held:
            return observed, None, cube_size, grasp_pose

        center = observed.cube_pose.position
        pick_center = (center.x, center.y, center.z)
        if math.dist(args.pick, pick_center) > POSITION_TOLERANCE:
            raise RuntimeError(f'Pickup differs from observed center {pick_center} by more than '
                               f'{POSITION_TOLERANCE:g} m')
        return observed, pick_center, cube_size, None

    def confirm_placement(self, expected_rest_center):
        deadline = time.monotonic() + 4
        stable_since = time.monotonic()
        reference = None
        reference_rotation = None
        while time.monotonic() < deadline:
            observed = self.observe_scene()
            if observed.held:
                raise RuntimeError('Simulator still reports the cube held after release')
            pose = observed.cube_pose
            center = (pose.position.x, pose.position.y, pose.position.z)
            rotation = pose_rotation(pose)
            if (reference is None or math.dist(center, reference) > 0.0005 or
                    (reference_rotation.inv() * rotation).magnitude() > 0.01):
                reference = center
                reference_rotation = rotation
                stable_since = time.monotonic()
            elif time.monotonic() - stable_since >= 0.3:
                break
            time.sleep(0.05)
        else:
            raise RuntimeError('Released cube did not settle within 4 seconds')

        scene = scene_diff()
        scene.world.collision_objects = [observed_cube(observed)]
        self.update_scene(scene)
        if math.dist(center, expected_rest_center) > POSITION_TOLERANCE:
            raise RuntimeError(f'Released cube settled at {center}, outside {POSITION_TOLERANCE:g} m '
                               f'of requested center {expected_rest_center}')
        return center

    # Grasp state and gripper commands
    def set_grasp(self, *, attached):
        """Confirm the simulator grasp first, then update and verify the MoveIt attachment."""
        self.confirmed_grasp = None
        try:
            observed = self.set_simulated_grasp(attached)
            self.transfer_scene_object(attached, observed)
            attachment = self.read_attached_cube()
            if (attachment is not None) != attached:
                raise RuntimeError('MoveIt did not apply the requested attachment')
            self.confirmed_grasp = attached
        except GraspRejected:
            # An explicit refusal never authorizes a planning-scene attachment.
            raise
        except (RuntimeError, KeyboardInterrupt) as write_error:
            try:
                attachment = self.reconcile_grasp()
            except (RuntimeError, KeyboardInterrupt) as recovery_error:
                detail = str(recovery_error) or 'interrupted'
                raise RuntimeError(f'Grasp state unconfirmed after {str(write_error) or "interrupt"}; '
                                   f'checking grasp and planning scene failed: {detail}') from recovery_error
            if isinstance(write_error, KeyboardInterrupt) or self.confirmed_grasp != attached:
                raise
            self.get_logger().warning(f'Confirmed grasp state after a write error: {write_error}')

        if attached:
            return measure_grasp(attachment, self.args.size)[1]
        return None

    def set_simulated_grasp(self, attached):
        if self.args.backend == 'gazebo':
            request = self.link.srv_type.Request(cmd='link' if attached else 'unlink',
                                                  parent='arm_link6', child='pick_cube_link')
            reply = self.result(self.link.call_async(request), 5, 'Gazebo grasp')
            if not reply.success:
                error = RuntimeError if reply.outcome_unknown else GraspRejected
                raise error(f'Gazebo grasp service: {reply.message}')
        elif attached:
            reply = self.result(self.link.call_async(SetBool.Request(data=True)), 5, 'MuJoCo grasp')
            if not reply.success:
                raise GraspRejected(f'MuJoCo grasp service: {reply.message}')

        observed = self.observe_scene()
        if self.args.backend == 'mujoco' and not attached:
            # MuJoCo releases on finger opening. Never send a second release command.
            deadline = time.monotonic() + 1.0
            while observed.held and time.monotonic() < deadline:
                time.sleep(.05)
                observed = self.observe_scene()
        if observed.held != attached:
            raise RuntimeError('Simulator grasp differs from the requested state')
        return observed

    def reconcile_grasp(self):
        """A missing reply may hide a successful write. Only repair MoveIt, never repeat a motion."""
        observed = self.observe_scene()
        attachment = self.read_attached_cube()
        held = observed.held

        if (attachment is not None) != held:
            repair_error = None
            try:
                self.transfer_scene_object(held, observed)
            except RuntimeError as error:
                repair_error = error
            # The repair reply can also be lost. Read back the state before deciding.
            attachment = self.read_attached_cube()
            if (attachment is not None) != held:
                raise RuntimeError('MoveIt attachment still differs from the simulator') from repair_error
        self.confirmed_grasp = held
        return attachment

    def transfer_scene_object(self, attached, observed):
        obj = AttachedCollisionObject(link_name=TOOL, touch_links=FINGER_LINKS)
        if attached:
            # Closing the jaws can displace the cube. Attach its measured shape
            # and pose in one scene update so MoveIt retains the grasp offset.
            obj.object = observed_cube(observed)
        else:
            obj.object.id = CUBE
        obj.object.operation = CollisionObject.ADD if attached else CollisionObject.REMOVE
        scene = scene_diff()
        scene.robot_state.attached_collision_objects = [obj]
        self.update_scene(scene)

    def fingers(self, position):
        goal = GripperCommand.Goal()
        goal.command.position = position
        goal.command.max_effort = 20.0
        try:
            grip = self.action(self.gripper, goal, 15)
            if grip.reached_goal:
                return
        except ActionAborted as error:
            # The GripperActionController reports a contact stop as ABORTED
            # with allow_stalling=false. Inspect the reported finger position.
            grip = error.result
        if position > 0 and grip.stalled and self.args.backend == 'mujoco' and self.observe_scene().pad_contact:
            return
        if not (position > 0 and grip.stalled and not grip.reached_goal and
                abs(grip.position - position) <= GRIPPER_CONTACT_TOLERANCE):
            raise RuntimeError(f'gripper did not reach the requested opening (position={grip.position})')

    def close_gripper(self, cube_size):
        position = close_position(cube_size)
        if self.args.backend == 'mujoco':
            # Approach contact before applying preload to avoid displacing the cube.
            self.fingers(position - MUJOCO_GRIPPER_PRELOAD)
            position += MUJOCO_GRIPPER_PRELOAD
        self.fingers(position)

    def open_at_destination(self, expected_rest_center):
        try:
            self.fingers(0.0)
        except (RuntimeError, KeyboardInterrupt):
            if self.args.backend == 'mujoco':
                # Opening can release the cube even when the action reply is lost.
                self.confirmed_grasp = None
                try:
                    self.confirmed_grasp = self.observe_scene().held
                    if not self.confirmed_grasp:
                        self.set_grasp(attached=False)
                        self.confirm_placement(expected_rest_center)
                except (RuntimeError, KeyboardInterrupt) as error:
                    self.get_logger().error(f'Could not reconcile the cube after the interrupted opening: {error}')
            raise

    # Arm planning, transport and recovery
    def plan_pickup_approach(self, pose, carry_to, cube_size):
        open_gripper = RobotState(is_diff=True)
        open_gripper.joint_state.name = ['gripper_finger_joint']
        open_gripper.joint_state.position = [0.]
        reply = self.solve_tool_pose(pose, open_gripper, True, 'pickup approach IK')
        check_moveit(reply.error_code, 'pickup approach IK')
        # IK may return the whole robot in a different order from the controller.
        joints = reply.solution.joint_state
        angles = dict(zip(joints.name, joints.position))
        if len(angles) != len(joints.name) or len(angles) != len(joints.position):
            raise RuntimeError('pickup approach IK returned inconsistent joint names and positions')
        names = list(ARM_JOINTS)
        positions = []
        for name in names:
            if name not in angles or not math.isfinite(angles[name]):
                raise RuntimeError(f'pickup approach IK returned no valid position for {name}')
            positions.append(angles[name])
        if carry_to is None:
            return names, positions

        # Preview the loaded carry with the actuated finger closed. MoveIt
        # derives the mimic joints from it, ignoring the open fingers in the IK.
        state = RobotState(is_diff=True, attached_collision_objects=[expected_grasp(cube_size)])
        state.joint_state.name = [*ARM_JOINTS, 'gripper_finger_joint']
        closure = close_position(cube_size)
        # Keep the original solution if it works. At a winding limit, unwind
        # one multi-turn joint at a time, starting with the largest angle.
        outer_turns = [i for i in (0, 3, 5) if abs(positions[i]) > math.pi]
        outer_turns.sort(key=lambda i: abs(positions[i]), reverse=True)
        while True:
            state.joint_state.position = [*positions, closure]
            try:
                self.check_tabletop_transfer(carry_to, state)
                return names, positions
            except NoCartesianPath:
                if not outer_turns:
                    raise
                joint = outer_turns.pop(0)
                positions[joint] = math.remainder(positions[joint], math.tau)

    def check_tabletop_transfer(self, destination, start):
        # The pickup cube still exists in the world. Check every arm/load
        # state against the scene, allowing contact only with that old copy.
        path = self.plan_straight_path(destination, start, avoid_collisions=False).joint_trajectory
        loaded = RobotState(is_diff=True, attached_collision_objects=start.attached_collision_objects)
        loaded.joint_state.name = list(start.joint_state.name)
        loaded.joint_state.position = list(start.joint_state.position)
        arm = [loaded.joint_state.name.index(name) for name in path.joint_names]
        previous = [loaded.joint_state.position[i] for i in arm]
        self.check_loaded_pose(loaded, source_on_table=True)
        for point in path.points:
            # Retiming can space trajectory points farther apart than the
            # sampled Cartesian waypoints. Check these gaps as well.
            differences = [end - begin for begin, end in zip(previous, point.positions)]
            count = max(1, math.ceil(sum(map(abs, differences)) / PREVIEW_JOINT_STEP))
            for sample in range(1, count + 1):
                for index, begin, delta in zip(arm, previous, differences):
                    loaded.joint_state.position[index] = begin + delta * (sample / count)
                self.check_loaded_pose(loaded, source_on_table=True)
            previous = point.positions

    def solve_tool_pose(self, pose, state, avoid_collisions, stage):
        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.group_name, ik.ik_link_name = GROUP, TOOL
        ik.pose_stamped.header.frame_id = FRAME
        ik.pose_stamped.pose = pose
        ik.robot_state = state
        ik.avoid_collisions = avoid_collisions
        ik.timeout.sec = 2
        return self.result(self.ik.call_async(request), 5, stage)

    def check_loaded_pose(self, state, source_on_table):
        request = GetStateValidity.Request(robot_state=state, group_name=GROUP)
        validity = self.result(self.validity.call_async(request), 5, 'destination collision check')
        if validity.valid:
            return
        if not validity.contacts:
            raise NoCartesianPath('MoveIt rejected the loaded arm state')
        for contact in validity.contacts:
            bodies = [(contact.body_type_1, contact.contact_body_1), (contact.body_type_2, contact.contact_body_2)]
            # Only the old world instance at pickup disappears. The carried
            # cube retains the same ID, but has body type ROBOT_ATTACHED.
            if source_on_table and (ContactInformation.WORLD_OBJECT, CUBE) in bodies:
                continue
            raise NoCartesianPath(f'loaded path is in collision: '
                                  f'{contact.contact_body_1} touches {contact.contact_body_2}')

    def plan_deposit_approach(self, release_center, cube_size, clearance, grasp_pose=None):
        # Open the fingers parallel to the divider when depositing into the deep compartment.
        yaw = -math.pi / 2 if self.args.place_in_basket else 0.0
        release_pose = tool_pose(release_center, cube_size, grasp_pose=grasp_pose, yaw=yaw)
        approach_pose = tool_pose(release_center, cube_size, clearance, grasp_pose=grasp_pose, yaw=yaw)
        # Check the tallest point first; an invalid clearance can exceed reach
        # by metres. Then follow the vertical insertion from release to approach.
        approach = self.solve_tool_pose(approach_pose, RobotState(is_diff=True), False, 'approach IK')
        if approach.error_code.val == MoveItErrorCodes.NO_IK_SOLUTION:
            raise RuntimeError('no reachable approach pose for this destination')
        check_moveit(approach.error_code, 'approach IK')

        predicted_load = [expected_grasp(cube_size)] if grasp_pose is None else []

        height = approach_pose.position.z - release_pose.position.z
        steps = max(1, math.ceil(abs(height) / CARTESIAN_STEP))
        failure = 'no reachable release pose for this destination'
        for state in release_ik_seeds(self.args.place_in_basket):
            if predicted_load:
                state.joint_state.name.append('gripper_finger_joint')
                state.joint_state.position.append(close_position(cube_size))
            for step in range(steps + 1):
                pose = pose_at(release_pose.position.x, release_pose.position.y,
                               release_pose.position.z + height * (step / steps))
                pose.orientation = release_pose.orientation
                solution = self.solve_tool_pose(pose, state, False, 'destination IK')
                if solution.error_code.val == MoveItErrorCodes.NO_IK_SOLUTION:
                    failure = 'no reachable release pose' if step == 0 else 'incomplete approach to destination'
                    break
                check_moveit(solution.error_code, 'destination IK')
                state = solution.solution
                state.is_diff = True
                # IK replies omit attachments. Preserve the measured grasp on
                # resume, or preview the expected load without editing the scene.
                state.attached_collision_objects = predicted_load
                try:
                    self.check_loaded_pose(state, source_on_table=bool(predicted_load))
                except NoCartesianPath as collision:
                    failure = str(collision)
                    break
            else:
                return release_pose, approach_pose
        raise RuntimeError(failure)

    def read_link_pose(self, link, frame=FRAME):
        request = GetPositionFK.Request()
        request.header.frame_id = frame
        request.fk_link_names = [link]
        request.robot_state.is_diff = True
        stage = f'locate {link} in {frame}'
        current = self.result(self.fk.call_async(request), 5, stage)
        check_moveit(current.error_code, stage)
        if current.fk_link_names != [link] or len(current.pose_stamped) != 1:
            raise RuntimeError(f'MoveIt did not return the requested pose for {link}')
        pose = current.pose_stamped[0].pose
        validate_pose(pose, link)
        return pose

    def lift_held_cube(self, transport_height, observed):
        tool = self.read_link_pose(TOOL)
        cube = observed.cube_pose
        edges = observed.cube_size
        size = observed.table_size
        center = (cube.position.x, cube.position.y, cube.position.z)
        x, y, z, half_cube, normal_z = table_coordinates(
            observed.table_pose, [edges.x, edges.y, edges.z], center, pose_rotation(cube))
        if abs(x) <= size.x / 2 + half_cube[0] and abs(y) <= size.y / 2 + half_cube[1]:
            # While over the pickup support, first lift vertically until
            # the bottom of the actual load clears the measured tabletop.
            if normal_z < 1e-6:
                raise RuntimeError('Cannot lift from a tabletop without an upward-facing support')
            height_above_table = (z - size.z / 2 - half_cube[2]) / normal_z
            transport_height = max(transport_height,
                                   tool.position.z + self.args.clearance - height_above_table)
        if tool.position.z < transport_height - 0.003:
            tool.position.z = transport_height
            self.move_straight_to(tool)

    def verify_lift(self):
        # Only MuJoCo can lose pad contact during the lift and report it here.
        if self.args.backend != 'mujoco':
            return
        observed = self.observe_scene()
        if not observed.held:
            self.confirmed_grasp = False
            raise RuntimeError('The MuJoCo gripper no longer holds the cube after lift')
        cube = observed.cube_pose
        edges = observed.cube_size
        center = (cube.position.x, cube.position.y, cube.position.z)
        x, y, z, half_cube, _ = table_coordinates(
            observed.table_pose, [edges.x, edges.y, edges.z], center, pose_rotation(cube))
        table = observed.table_size
        if (abs(x) <= table.x / 2 + half_cube[0] and abs(y) <= table.y / 2 + half_cube[1]
                and z - half_cube[2] <= table.z / 2 + TABLE_CONTACT_ALLOWANCE):
            raise RuntimeError('Measured cube did not clear the MuJoCo tabletop after lift')

    def move_to_arm_joints(self, names, positions):
        targets = [JointConstraint(joint_name=name, position=position, tolerance_above=.001,
                                   tolerance_below=.001, weight=1.)
                   for name, position in zip(names, positions)]
        goal = MoveGroup.Goal()
        goal.request.group_name = GROUP
        goal.request.goal_constraints = [Constraints(joint_constraints=targets)]
        goal.request.start_state.is_diff = True
        goal.request.allowed_planning_time = 8.0
        goal.request.num_planning_attempts = 5
        goal.request.max_velocity_scaling_factor = SPEED
        goal.request.max_acceleration_scaling_factor = SPEED
        goal.planning_options.planning_scene_diff = scene_diff()
        self.action(self.move, goal, 90)

    def plan_straight_path(self, pose, start_state=None, *, avoid_collisions=True):
        request = GetCartesianPath.Request()
        request.header.frame_id = FRAME
        request.group_name, request.link_name = GROUP, TOOL
        request.start_state.is_diff = True
        if start_state is not None:
            request.start_state = start_state
        request.waypoints = [pose]
        request.max_step = CARTESIAN_STEP
        request.jump_threshold = 3.0
        request.avoid_collisions = avoid_collisions
        request.max_velocity_scaling_factor = SPEED
        request.max_acceleration_scaling_factor = SPEED
        path = self.result(self.cartesian.call_async(request), 15, 'Cartesian planning')
        if path.error_code.val == MoveItErrorCodes.NO_IK_SOLUTION:
            raise NoCartesianPath('Cartesian planning returned NO_IK_SOLUTION')
        check_moveit(path.error_code, 'Cartesian planning')
        trajectory = path.solution.joint_trajectory
        if not 0.0 <= path.fraction <= 1.0:
            raise RuntimeError(f'Cartesian planning returned an invalid fraction ({path.fraction})')
        if path.fraction < .999999 or not trajectory.points:
            raise NoCartesianPath(f'Cartesian path is incomplete ({path.fraction:.1%})')
        if sorted(trajectory.joint_names) != list(ARM_JOINTS):
            raise RuntimeError('Cartesian path does not contain exactly the six arm joints')
        for point in trajectory.points:
            if len(point.positions) != len(ARM_JOINTS) or not all(map(math.isfinite, point.positions)):
                raise RuntimeError('Cartesian path contains invalid joint positions')
        return path.solution

    def move_straight_to(self, pose):
        self.action(self.execute, ExecuteTrajectory.Goal(trajectory=self.plan_straight_path(pose)), 60)

    def approach_basket(self, release_pose, above_pose):
        # A reachable pose above the rim can put the elbow against the mast on
        # descent. Work upwards from the release point with the attached cube
        # and command the joint configuration at the top of that clear path.
        for state in release_ik_seeds(for_basket=True):
            ik_result = self.solve_tool_pose(release_pose, state, True, 'basket release IK')
            if ik_result.error_code.val in (MoveItErrorCodes.NO_IK_SOLUTION,
                                            MoveItErrorCodes.GOAL_IN_COLLISION):
                continue
            check_moveit(ik_result.error_code, 'basket release IK')
            # The IK reply carries the calculated joints. Use the attachment
            # currently in MoveIt's scene for the reverse collision check.
            start = ik_result.solution
            start.is_diff = True
            start.attached_collision_objects = []
            try:
                ascent = self.plan_straight_path(above_pose, start).joint_trajectory
            except NoCartesianPath:
                continue
            self.move_to_arm_joints(ascent.joint_names, ascent.points[-1].positions)
            return
        raise RuntimeError('no collision-free vertical entry to the basket from above its rim')
