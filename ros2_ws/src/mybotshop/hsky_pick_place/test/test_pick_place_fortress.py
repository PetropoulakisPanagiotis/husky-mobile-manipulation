"""Run the operator's CLI against an isolated Fortress world and measure the cube."""
import math
import os
from pathlib import Path
import re
import select
import signal
import subprocess
import time
import uuid

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Point, Pose, Quaternion
from hsky_sim_interfaces.srv import ObservePickScene
from moveit_msgs.msg import CollisionObject, PlanningScene, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
import pytest
import rclpy
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener

from test_sim_launch import stop_simulation


def wait_for_output(process, log, text, timeout=100):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        output = log.read_text(errors='replace')
        if text in output:
            return
        assert process.poll() is None, output[-6000:]
        time.sleep(0.02)
    pytest.fail(f'Timed out waiting for {text!r}: {output[-6000:]}')


def cube_position():
    output = subprocess.check_output(['ign', 'model', '-m', 'pick_cube', '-p'],
                                     text=True, timeout=15)
    match = re.search(r'Pose \[ XYZ .*?\n\s*\[([\d.eE+\- ]+)\]', output)
    assert match, output
    return tuple(map(float, match[1].split()))


@pytest.fixture
def robot(tmp_path, monkeypatch):
    namespace = 'test_pick_robot'
    monkeypatch.setenv('ROS_DOMAIN_ID', os.environ.get('HSKY_TEST_DOMAIN_ID', '91'))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('IGN_PARTITION', 'pick_' + uuid.uuid4().hex)
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros'))
    launch_log = tmp_path / 'simulation.log'
    with launch_log.open('w') as f:
        sim = subprocess.Popen(['ros2', 'launch', 'hsky_pick_place', 'pick_place_sim.launch.py',
                                'headless:=true', 'top_accessory:=basket', 'namespace:=' + namespace],
                               stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        wait_for_output(sim, launch_log, 'Configured and activated')
        rclpy.init()
        node = rclpy.create_node('test_observer', namespace=namespace,
                                 cli_args=['--ros-args', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static'])
        try:
            yield node
        finally:
            node.destroy_node()
            rclpy.shutdown()
    finally:
        stop_simulation(sim, launch_log)


def request(node, service, name, query):
    client = node.create_client(service, name)
    try:
        assert client.wait_for_service(timeout_sec=12), name
        response = client.call_async(query)
        rclpy.spin_until_future_complete(node, response, timeout_sec=8)
        assert response.done(), name
        return response.result()
    finally:
        node.destroy_client(client)


def interrupt_task(node, log, arguments, after):
    executable = Path(get_package_prefix('hsky_pick_place')) / 'lib/hsky_pick_place/pick_place'
    child = subprocess.Popen([executable, '--namespace', node.get_namespace(), *arguments],
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    output = bytearray()
    try:
        # A file polling interval can let MoveIt accept the next trajectory.
        # Wake up on the stage message itself so SIGINT reaches the intended step.
        deadline = time.monotonic() + 100
        while after.encode() not in output:
            ready, _, _ = select.select([child.stdout], [], [], max(0, deadline - time.monotonic()))
            chunk = child.stdout.read1(8192) if ready else b''
            assert chunk, f'Waiting for {after!r}: {output.decode(errors="replace")}'
            output.extend(chunk)
        child.send_signal(signal.SIGINT)
        remaining, _ = child.communicate(timeout=25)
        output.extend(remaining)
        text = output.decode(errors='replace')
        assert child.returncode == 1, text
        return text
    finally:
        if child.poll() is None:
            child.kill()
            child.wait()
        log.write_bytes(output)


def test_table_basket_and_recovery(robot, tmp_path):
    cli = ['ros2', 'run', 'hsky_pick_place', 'pick_place', '--namespace', robot.get_namespace()]
    start = ['.48', '-.12', '.10']
    end = ['.48', '.12', '.10']
    initial = cube_position()
    for pick, place, extra, reason in [
        (end, start, [], 'Pickup differs from observed center'),
        (['.48', '-.10', '.10'], end, [], 'Pickup differs from observed center'),
        (start, ['.48', '.12', '.18'], [], 'full support'),
        (start, ['1.35', '.12', '.10'], [], 'full support'),
        (start, end, ['--clearance', '2.5'], 'approach'),
    ]:
        rejected = subprocess.run(cli + ['--pick', *pick, '--place', *place, *extra],
                                  capture_output=True, text=True, timeout=40)
        output = rejected.stderr + rejected.stdout
        assert rejected.returncode == 1 and reason in output, output
        assert 'Gripper open' not in output, output
        assert math.dist(initial, cube_position()) < .003

    # A reachable IK solution can still put the cube inside an existing obstacle.
    box = CollisionObject(id='blocked_destination')
    box.header.frame_id = 'arm_link_base'
    box.pose = Pose(position=Point(x=.48, y=.12, z=.125), orientation=Quaternion(w=1.))
    box.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[.10, .09, .11])]
    box.primitive_poses = [Pose(orientation=Quaternion(w=1.))]
    scene = PlanningScene(is_diff=True)
    scene.robot_state.is_diff = True
    scene.world.collision_objects = [box]
    assert request(robot, ApplyPlanningScene, 'apply_planning_scene', ApplyPlanningScene.Request(scene=scene)).success
    blocked = subprocess.run(cli + ['--pick', *start, '--place', *end],
                             capture_output=True, text=True, timeout=45)
    assert blocked.returncode == 1 and 'check destination clearance' in blocked.stderr, blocked.stderr
    assert 'Gripper open' not in blocked.stderr
    assert math.dist(initial, cube_position()) < .003
    box.pose.position.y = 0.
    box.pose.position.z = .211
    box.primitives[0].dimensions = [.024] * 3
    assert request(robot, ApplyPlanningScene, 'apply_planning_scene', ApplyPlanningScene.Request(scene=scene)).success
    blocked = subprocess.run(cli + ['--pick', *start, '--place', *end],
                             capture_output=True, text=True, timeout=45)
    assert blocked.returncode == 1 and 'plan pickup and transport' in blocked.stderr, blocked.stderr
    assert 'Gripper open' not in blocked.stderr
    observed = request(robot, ObservePickScene, 'observe_pick_scene', ObservePickScene.Request())
    assert observed.success and not observed.held
    assert math.dist(initial, cube_position()) < .003

    box.operation = CollisionObject.REMOVE
    assert request(robot, ApplyPlanningScene, 'apply_planning_scene', ApplyPlanningScene.Request(scene=scene)).success

    log = interrupt_task(robot, tmp_path / 'interrupted.log',
                         ['--pick', *start, '--place', *end], 'Cube lifted')
    assert '--resume-place' in log, log
    duplicate_pick = subprocess.run(cli + ['--pick', *start, '--place', *end],
                                    capture_output=True, text=True, timeout=30)
    assert duplicate_pick.returncode == 1 and 'Cube already held' in duplicate_pick.stderr
    assert duplicate_pick.stderr.count('use --resume-place') == 1
    assert 'Gripper open' not in duplicate_pick.stderr
    for extra, reason in [
        (['--place', '.48', '.12', '.20'], 'check destination support'),
        (['--place', *end, '--size', '.06'], 'differs from the attached cube'),
    ]:
        held = subprocess.run(cli + ['--resume-place', *extra], capture_output=True, text=True, timeout=30)
        assert held.returncode == 1 and reason in held.stderr and 'grasp was active' in held.stderr, held.stderr
        assert 'Cube above destination' not in held.stderr
    for args, expected in [
        (['--resume-place', '--place', *end, '--ros-args', '-r', 'move_action:=absent_move_action'],
         (initial[0], initial[1] + .24, initial[2])),
        (['--pick', *end, '--place', *start], initial),
        (['--pick', *start, '--place', *start], initial),
        (['--pick', *start, '--place-in-basket'], (-.469, .05, .26628)),
    ]:
        task = subprocess.run(cli + args, capture_output=True, text=True, timeout=140)
        output = task.stderr + task.stdout
        assert task.returncode == 0 and 'Placement verified' in output, output
        measured = cube_position()
        print(' '.join(args), 'settled in Gazebo world at', measured, flush=True)
        assert math.dist(measured, expected) < .006, (measured, expected)


@pytest.mark.parametrize('basket', [False, True])
def test_deposit_with_measured_pickup_offset(robot, tmp_path, basket):
    cli = ['ros2', 'run', 'hsky_pick_place', 'pick_place', '--namespace', robot.get_namespace(),
           '--pick', '.48', '-.12', '.10']
    destination = ['--place-in-basket'] if basket else ['--place', '.48', '.12', '.10']
    output = tmp_path / 'offset.log'
    with output.open('w') as stream:
        task = subprocess.Popen(cli + destination, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        wait_for_output(task, output, 'Destination checked')
        # Shift along the length of the finger pads after the initial scene snapshot.
        moved = subprocess.check_output([
            'ign', 'service', '-s', '/world/pick_place/set_pose', '--reqtype', 'ignition.msgs.Pose',
            '--reptype', 'ignition.msgs.Boolean', '--timeout', '4000', '--req',
            'name: "pick_cube", position: { x: .661, y: -.111, z: .4966 }, orientation: { w: 1 }'
        ], text=True)
        assert 'true' in moved
        other = subprocess.run(cli + ['--place', '.46', '.06', '.10'], timeout=15, text=True, capture_output=True)
        assert other.returncode == 1 and 'Another pick-and-place task is active' in other.stderr, other.stderr
        assert 'Gripper open' not in other.stderr and 'Controllers and planning services ready' not in other.stderr
        wait_for_output(task, output, 'Gripper closed; cube attached')
        query = GetPlanningScene.Request()
        query.components.components = PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        held = request(robot, GetPlanningScene, 'get_planning_scene', query).scene.robot_state.attached_collision_objects
        attached = next(item.object for item in held if item.object.id == 'pick_cube')
        assert attached.header.frame_id == 'tool0'
        assert .007 < abs(attached.pose.position.y) < .011, attached.pose
        assert task.wait(timeout=150) == 0, output.read_text()
        assert 'Placement verified' in output.read_text()
        target = (-.469, .05, .26628) if basket else (.661, .12, .4966)
        measured = cube_position()
        print('9 mm pickup displacement, basket=', basket, 'measured world center', measured, flush=True)
        assert math.dist(measured, target) < .005
    finally:
        if task.poll() is None:
            os.killpg(task.pid, signal.SIGINT)
            task.wait(timeout=25)


def test_interrupted_retreat_updates_the_released_cube(robot, tmp_path):
    buffer = Buffer()
    listener = TransformListener(buffer, robot)
    log = interrupt_task(robot, tmp_path / 'release.log', ['--pick', '.48', '-.12', '.10', '--place-in-basket'],
                         'Cube released at requested center')
    assert 'retreat: interrupted' in log and 'Placement verified' in log, log
    query = GetPlanningScene.Request()
    query.components.components = (PlanningSceneComponents.WORLD_OBJECT_GEOMETRY |
                                   PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
    scene = request(robot, GetPlanningScene, 'get_planning_scene', query).scene
    assert not scene.robot_state.attached_collision_objects
    cube = next(obj for obj in scene.world.collision_objects if obj.id == 'pick_cube')
    deadline = time.monotonic() + 5
    while not buffer.can_transform('arm_link_base', cube.header.frame_id, Time()) and time.monotonic() < deadline:
        rclpy.spin_once(robot, timeout_sec=.05)
    transform = buffer.lookup_transform('arm_link_base', cube.header.frame_id, Time()).transform
    listener.unregister()

    def xyz(p):
        return [p.x, p.y, p.z]

    def rotation(q):
        return Rotation.from_quat([q.x, q.y, q.z, q.w])

    center = rotation(cube.pose.orientation).apply(xyz(cube.primitive_poses[0].position)) + xyz(cube.pose.position)
    planned = rotation(transform.rotation).apply(center) + xyz(transform.translation)
    reading = request(robot, ObservePickScene, 'observe_pick_scene', ObservePickScene.Request())
    assert reading.success and not reading.held
    physical = xyz(reading.cube_pose.position)
    print('After retreat interruption, MoveIt', planned, 'Gazebo', physical, flush=True)
    assert math.dist(planned, physical) < .001
    assert math.dist(physical, (-.65, .05, -.13032)) < .005


def test_resume_lifts_off_the_table_before_carrying_to_the_basket(robot, tmp_path):
    def held_center():
        reading = request(robot, ObservePickScene, 'observe_pick_scene', ObservePickScene.Request())
        assert reading.success and reading.held, reading
        p = reading.cube_pose.position
        return p.x, p.y, p.z

    resume = ['--resume-place', '--place-in-basket']
    interrupt_task(robot, tmp_path / 'closed.log',
                   ['--pick', '.48', '-.12', '.10', '--place-in-basket'], 'cube attached')
    on_table = held_center()
    assert on_table == pytest.approx((.48, -.12, .10), abs=.004)

    interrupt_task(robot, tmp_path / 'lifted.log', resume, 'cube at transport height')
    lifted = held_center()
    print('Basket resume lifted from', on_table, 'to', lifted, flush=True)
    assert lifted == pytest.approx((*on_table[:2], .20), abs=.004)

    interrupt_task(robot, tmp_path / 'still_lifted.log', resume, 'cube at transport height')
    assert held_center() == pytest.approx(lifted, abs=.003)

    interrupt_task(robot, tmp_path / 'at_rim.log', resume, 'Cube above destination')
    at_rim = held_center()
    assert at_rim == pytest.approx((-.65, .05, .10), abs=.004)
    interrupt_task(robot, tmp_path / 'still_at_rim.log', resume, 'cube at transport height')
    assert held_center() == pytest.approx(at_rim, abs=.003)

    task = subprocess.run(['ros2', 'run', 'hsky_pick_place', 'pick_place', '--namespace',
                           robot.get_namespace(), *resume], text=True, capture_output=True, timeout=140)
    assert task.returncode == 0 and 'Placement verified' in task.stderr, task.stderr
    assert cube_position() == pytest.approx((-.469, .05, .26628), abs=.005)


def test_release_scene_failure_blocks_empty_resume(robot, tmp_path):
    from rclpy.callback_groups import ReentrantCallbackGroup

    # Relay normal scene edits to the running MoveIt, and explicitly refuse
    # both attempts to remove its attachment after Gazebo releases the cube.
    apply = robot.create_client(ApplyPlanningScene, 'apply_planning_scene')
    assert apply.wait_for_service(timeout_sec=10)
    removals = []

    async def apply_except_removal(edit, reply):
        if any(obj.object.operation == CollisionObject.REMOVE
               for obj in edit.scene.robot_state.attached_collision_objects):
            removals.append(edit)
            reply.success = False
            return reply
        return await apply.call_async(edit)

    proxy = robot.create_service(ApplyPlanningScene, 'refuse_removal', apply_except_removal,
                                 callback_group=ReentrantCallbackGroup())
    cli = ['ros2', 'run', 'hsky_pick_place', 'pick_place', '--namespace', robot.get_namespace()]
    path = tmp_path / 'failed_removal.log'
    with path.open('w') as output:
        first = subprocess.Popen([*cli, '--pick', '.48', '-.12', '.10', '--place', '.48', '.12', '.10',
                                  '--ros-args', '-r', 'apply_planning_scene:=refuse_removal'],
                                 stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        deadline = time.monotonic() + 125
        while first.poll() is None and time.monotonic() < deadline:
            rclpy.spin_once(robot, timeout_sec=.05)
        log = path.read_text()
        assert first.poll() == 1 and len(removals) == 2, log
        assert 'MoveIt attachment still differs from the simulator' in log and 'use --resume-place' not in log
        reading = request(robot, ObservePickScene, 'observe_pick_scene', ObservePickScene.Request())
        assert reading.success and not reading.held
    finally:
        if first.poll() is None:
            os.killpg(first.pid, signal.SIGINT)
            first.wait(timeout=20)
        robot.destroy_service(proxy)
        robot.destroy_client(apply)
    resume = subprocess.run([*cli, '--resume-place', '--place', '.48', '-.12', '.10'],
                            capture_output=True, text=True, timeout=40)
    assert resume.returncode == 1 and 'Simulator grasp and MoveIt attachment disagree' in resume.stderr, resume.stderr
    assert 'Destination checked' not in resume.stderr, resume.stderr
