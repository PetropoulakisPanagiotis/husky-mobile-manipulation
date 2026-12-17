"""Exercise the measured geometry and release checks with deterministic observations."""
from copy import deepcopy
from functools import partial
from types import SimpleNamespace
from unittest.mock import Mock

from geometry_msgs.msg import Quaternion, Vector3
from hsky_sim_interfaces.srv import ObservePickScene
from hsky_pick_place import robot as robot_module
from hsky_pick_place.geometry import (
    CUBE, TOOL, box, check_table_support, observed_cube, pose_at, pose_rotation, tool_pose,
)
from hsky_pick_place.robot import GraspRejected, PickPlace, ReplyTimeout
from moveit_msgs.msg import AttachedCollisionObject
from moveit_msgs.srv import GetPlanningScene
import pytest


def test_read_grasp_again_after_a_lost_reply():
    robot = Mock()
    lost, retry = Mock(), Mock()
    robot.get_scene.call_async.side_effect = [lost, retry]
    robot.result.side_effect = [ReplyTimeout('read timed out'), GetPlanningScene.Response()]

    assert PickPlace.read_attached_cube(robot) is None
    robot.get_scene.remove_pending_request.assert_called_once_with(lost)
    assert robot.get_scene.call_async.call_count == 2
    assert robot.result.call_args.args[0] is retry


@pytest.fixture
def observed_scene():
    # Deliberately translate the table and use dimensions different from the SDF.
    observed = ObservePickScene.Response(
        success=True, cube_pose=pose_at(.78, -.12, .12), cube_size=Vector3(x=.04, y=.04, z=.04),
        table_pose=pose_at(.78, 0., .06), table_size=Vector3(x=.32, y=.6, z=.08))
    robot = Mock()
    robot.args = SimpleNamespace(pick=(.78, -.12, .12), place=(.78, .12, .12), size=.04,
                                 resume_place=False, place_in_basket=False)
    robot.read_attached_cube.return_value = None
    robot.observe_scene.side_effect = lambda: deepcopy(observed)
    return robot, observed


@pytest.mark.parametrize('inverted', [False, True])
def test_precheck_uses_observed_pose_and_table(observed_scene, inverted):
    robot, obj = observed_scene
    if inverted:
        obj.table_pose.orientation = Quaternion(x=1., w=0.)
    robot.args.pick = (.782, -.12, .12)
    observed, pick, width, grasp = PickPlace.synchronize_pick_scene(robot)
    assert (pick, width, grasp) == ((.78, -.12, .12), .04, None)
    assert observed.table_pose == obj.table_pose
    table, cube = robot.update_scene.call_args.args[0].world.collision_objects
    assert table.pose.position.x == pytest.approx(.78)
    physical_top = obj.table_pose.position.z + obj.table_size.z / 2
    assert table.pose.position.z + table.primitives[0].dimensions[2] / 2 == pytest.approx(physical_top - .003)
    physical_bottom = obj.table_pose.position.z - obj.table_size.z / 2
    assert table.pose.position.z - table.primitives[0].dimensions[2] / 2 == pytest.approx(physical_bottom)
    assert cube.pose == obj.cube_pose
    robot.args.pick = (.78, -.10, .12)
    with pytest.raises(RuntimeError, match='Pickup differs from observed'):
        PickPlace.synchronize_pick_scene(robot)
    assert robot.update_scene.call_args.args[0].world.collision_objects[-1].pose == obj.cube_pose


@pytest.mark.parametrize('fault', [
    'cube center', 'cube dimensions', 'table dimensions', 'table orientation', 'table thickness',
])
def test_invalid_observation_never_reaches_moveit(observed_scene, fault):
    robot, observed = observed_scene
    robot.observer = Mock()
    robot.observe_scene = partial(PickPlace.observe_scene, robot)
    robot.result.return_value = observed
    if fault == 'cube center':
        observed.cube_pose.position.x = float('nan')
    elif fault == 'cube dimensions':
        observed.cube_size.z = float('inf')
    elif fault == 'table dimensions':
        observed.table_size.y = -0.5
    elif fault == 'table orientation':
        observed.table_pose.orientation.w = 0.0
    else:
        observed.table_size.z = 0.001
    with pytest.raises(RuntimeError, match=fault):
        PickPlace.synchronize_pick_scene(robot)
    robot.update_scene.assert_not_called()


def test_support_and_resume_use_simulator_state(observed_scene):
    robot, obj = observed_scene
    robot.args.place = (.78, .12, .20)
    with pytest.raises(RuntimeError, match='full support'):
        check_table_support(obj, robot.args.place)
    robot.args.place = (.93, .12, .12)
    with pytest.raises(RuntimeError, match='full support'):
        check_table_support(obj, robot.args.place)
    robot.args.place = (.78, .12, .12)
    robot.args.resume_place = True
    attached = AttachedCollisionObject(link_name=TOOL, object=observed_cube(obj))
    attached.object.header.frame_id = TOOL
    robot.read_attached_cube.return_value = attached
    with pytest.raises(RuntimeError, match='disagree'):
        PickPlace.synchronize_pick_scene(robot)
    obj.held = True
    _, pick, width, grasp_pose = PickPlace.synchronize_pick_scene(robot)
    assert pick is None and width == .04 and grasp_pose is not None
    assert len(robot.update_scene.call_args.args[0].world.collision_objects) == 1


def test_release_waits_for_settling_and_syncs_wrong_location(observed_scene):
    robot, obj = observed_scene
    falling = deepcopy(obj)
    falling.cube_pose.position.z += .08
    samples = iter([falling, obj])
    robot.observe_scene.side_effect = lambda: next(samples, obj)
    with pytest.raises(RuntimeError, match='outside'):
        PickPlace.confirm_placement(robot, (.78, -.12, .20))
    assert robot.update_scene.call_args.args[0].world.collision_objects[0].pose == obj.cube_pose
    assert PickPlace.confirm_placement(robot, (.78, -.12, .12)) == (.78, -.12, .12)


def test_resume_uses_attached_box_size_and_grasp_transform(observed_scene):
    robot, observation = observed_scene
    observation.held = True
    observation.cube_size = Vector3(x=.08, y=.08, z=.08)
    robot.args.pick, robot.args.size, robot.args.resume_place = None, None, True
    obj = box(CUBE, pose_at(.01, 0., -.04), [.08] * 3)
    obj.header.frame_id = TOOL
    obj.pose.orientation = Quaternion(x=1., w=0.)
    obj.primitive_poses[0].position.y = .01
    robot.read_attached_cube.return_value = AttachedCollisionObject(link_name=TOOL, object=obj)

    _, pick, width, grasp = PickPlace.synchronize_pick_scene(robot)
    assert pick is None and width == .08
    tool = tool_pose((.5, .05, .12), width, grasp_pose=grasp)
    assert (tool.position.x, tool.position.y, tool.position.z) == pytest.approx((.49, .04, .08))
    robot.args.size = .04
    with pytest.raises(RuntimeError, match='differs from the attached cube'):
        PickPlace.synchronize_pick_scene(robot)


@pytest.mark.parametrize('fault', ['shape', 'size', 'center', 'orientation'])
def test_resume_rejects_invalid_attached_cube(observed_scene, fault):
    robot, observed = observed_scene
    robot.args.resume_place = True
    observed.held = True
    cube = observed_cube(observed)
    cube.header.frame_id = TOOL
    if fault == 'shape':
        cube.primitives.clear()
    elif fault == 'size':
        cube.primitives[0].dimensions[2] = -1.
    elif fault == 'center':
        cube.pose.position.x = float('inf')
    else:
        cube.primitive_poses[0].orientation.w = 0.
    robot.read_attached_cube.return_value = AttachedCollisionObject(link_name=TOOL, object=cube)
    with pytest.raises(RuntimeError, match='pick_cube'):
        PickPlace.synchronize_pick_scene(robot)
    robot.update_scene.assert_not_called()


@pytest.mark.parametrize('relative_rotation', [
    Quaternion(y=1., w=0.),                                # reversed local XY
    Quaternion(x=.999999996, z=-.000089, w=-.0000025),     # measured at pickup
])
def test_resume_keeps_wrist_down_for_an_aligned_cube(relative_rotation):
    # An equivalent resting pose needs no half-turn or sub-tolerance tilt.
    grasp = pose_at(.008, .003, -.025)
    grasp.orientation = relative_rotation
    tool = tool_pose((.48, .12, .10), .06, grasp_pose=grasp)
    downward = tool_pose((.48, .12, .10), .06)
    rotation = pose_rotation(tool)
    assert (rotation.inv() * pose_rotation(downward)).magnitude() < 1e-8
    assert (tool.position.x, tool.position.y, tool.position.z) == pytest.approx((.472, .123, .075))


def test_resume_refuses_attachment_on_chassis():
    robot = Mock()
    response = GetPlanningScene.Response()
    obj = box(CUBE, pose_at(0., 0., 0.), [.06] * 3)
    response.scene.robot_state.attached_collision_objects = [AttachedCollisionObject(link_name='base_link', object=obj)]
    robot.result.return_value = response
    with pytest.raises(RuntimeError, match='attached to base_link'):
        PickPlace.read_attached_cube(robot)


@pytest.fixture
def grasp_client():
    robot = Mock()
    robot.args.backend = 'gazebo'
    robot.args.size = .04
    robot.set_simulated_grasp = partial(PickPlace.set_simulated_grasp, robot)
    robot.reconcile_grasp = partial(PickPlace.reconcile_grasp, robot)
    return robot


@pytest.mark.parametrize('hold', [True, False])
@pytest.mark.parametrize('fault', ['physics_ack', 'scene_ack', 'interrupt'])
def test_grasp_reconciles_committed_writes(grasp_client, hold, fault):
    robot = grasp_client
    observed = ObservePickScene.Response(success=True, held=not hold)
    cube = box('pick_cube', pose_at(0., 0., -.015), [.04] * 3)
    cube.header.frame_id = TOOL
    attached = AttachedCollisionObject(link_name=TOOL, object=cube)
    state = {'moveit': not hold}
    robot.observe_scene.side_effect = lambda: observed
    robot.read_attached_cube.side_effect = lambda: attached if state['moveit'] else None

    def apply_physics(*_args):
        observed.held = hold
        if fault == 'physics_ack':
            raise RuntimeError('delayed link acknowledgement')
        if fault == 'interrupt':
            raise KeyboardInterrupt()
        return SimpleNamespace(success=True)

    def apply_scene(requested, scene):
        state['moveit'] = requested
        if fault == 'scene_ack':
            raise RuntimeError('delayed planning scene acknowledgement')

    robot.result.side_effect = apply_physics
    robot.transfer_scene_object.side_effect = apply_scene
    if fault == 'interrupt':
        with pytest.raises(KeyboardInterrupt):
            PickPlace.set_grasp(robot, attached=hold)
    else:
        PickPlace.set_grasp(robot, attached=hold)
    assert observed.held == state['moveit'] == robot.confirmed_grasp == hold
    robot.link.srv_type.Request.assert_called_once_with(
        cmd='link' if hold else 'unlink', parent='arm_link6', child='pick_cube_link')
    robot.link.call_async.assert_called_once()


def test_rotating_cube_has_to_stop_before_reporting_rest(observed_scene, monkeypatch):
    from scipy.spatial.transform import Rotation

    robot, obj = observed_scene
    clock = Mock()
    clock.monotonic.return_value = 0.
    clock.sleep.side_effect = lambda delay: setattr(clock.monotonic, 'return_value', clock.monotonic() + delay)
    monkeypatch.setattr(robot_module, 'time', clock)
    spin_until = 10.
    observed_times = []

    def observe():
        t = clock.monotonic()
        observed_times.append(t)
        q = Rotation.from_euler('z', min(t, spin_until)).as_quat()
        if len(observed_times) % 2:
            q = -q
        obj.cube_pose.orientation = Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])
        return obj

    robot.observe_scene.side_effect = observe
    with pytest.raises(RuntimeError, match='did not settle'):
        PickPlace.confirm_placement(robot, (.78, -.12, .12))
    robot.update_scene.assert_not_called()
    spin_until = clock.monotonic() + .6
    assert PickPlace.confirm_placement(robot, (.78, -.12, .12)) == (.78, -.12, .12)
    assert observed_times[-1] >= spin_until + .29


def test_explicit_physical_conflict_does_not_repair_an_attachment(grasp_client):
    robot = grasp_client
    robot.result.return_value = SimpleNamespace(
        success=False, outcome_unknown=False, message='A different grasp is active')
    with pytest.raises(GraspRejected, match='different grasp'):
        PickPlace.set_grasp(robot, attached=True)
    robot.transfer_scene_object.assert_not_called()
    assert robot.confirmed_grasp is None


def test_mujoco_release_waits_for_open_fingers_without_requesting_another_motion(grasp_client):
    robot = grasp_client
    robot.args.backend = 'mujoco'
    opened = ObservePickScene.Response(success=True, held=False)
    robot.observe_scene.side_effect = [ObservePickScene.Response(success=True, held=True), opened]
    robot.read_attached_cube.return_value = None
    PickPlace.set_grasp(robot, attached=False)
    robot.link.call_async.assert_not_called()
    robot.transfer_scene_object.assert_called_once_with(False, opened)
    assert robot.confirmed_grasp is False


@pytest.mark.parametrize('backend', ['gazebo', 'mujoco'])
@pytest.mark.parametrize('retry_works', [True, False])
def test_release_retries_only_the_scene_removal(grasp_client, backend, retry_works):
    robot = grasp_client
    robot.args.backend = backend
    robot.result.return_value = SimpleNamespace(success=True)
    robot.observe_scene.return_value = ObservePickScene.Response(success=True, held=False)
    attached = AttachedCollisionObject(link_name=TOOL)
    robot.transfer_scene_object.side_effect = [RuntimeError('lost'), None if retry_works else RuntimeError('refused')]
    robot.read_attached_cube.side_effect = [attached, None if retry_works else attached]
    if retry_works:
        PickPlace.set_grasp(robot, attached=False)
        assert robot.confirmed_grasp is False
    else:
        with pytest.raises(RuntimeError, match='MoveIt attachment still differs from the simulator'):
            PickPlace.set_grasp(robot, attached=False)
        assert robot.confirmed_grasp is None
    assert robot.transfer_scene_object.call_count == 2
    assert robot.link.call_async.call_count == (1 if backend == 'gazebo' else 0)


@pytest.mark.parametrize('held', [False, True])
def test_resume_rejects_mismatched_grasp_before_scene_update(observed_scene, held):
    robot, observation = observed_scene
    robot.args.resume_place = True
    observation.held = held
    robot.read_attached_cube.return_value = None if held else AttachedCollisionObject(link_name=TOOL)
    with pytest.raises(RuntimeError, match='Simulator grasp and MoveIt attachment disagree'):
        PickPlace.synchronize_pick_scene(robot)
    assert robot.confirmed_grasp is None
    robot.update_scene.assert_not_called()


def test_resume_requires_simulator_observation(observed_scene):
    robot, _ = observed_scene
    robot.args.resume_place = True
    robot.read_attached_cube.return_value = AttachedCollisionObject(link_name=TOOL)
    robot.observe_scene.side_effect = ReplyTimeout('observer unavailable')
    with pytest.raises(ReplyTimeout, match='observer unavailable'):
        PickPlace.synchronize_pick_scene(robot)
    assert robot.confirmed_grasp is None
    robot.update_scene.assert_not_called()
