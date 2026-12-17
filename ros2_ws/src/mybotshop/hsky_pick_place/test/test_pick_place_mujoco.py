"""Verify MuJoCo contact grasps, release during opening and measured placement."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import math
import os
import signal
import subprocess

from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
import pytest
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from std_srvs.srv import SetBool

if os.environ.get('HSKY_ENABLE_MUJOCO') != '1':
    pytest.skip('MuJoCo build is disabled', allow_module_level=True)

from hsky_sim_interfaces.srv import ObservePickScene


@contextmanager
def launch(log, package, filename, *options):
    with log.open('w') as stream:
        process = subprocess.Popen(
            ['ros2', 'launch', package, filename, 'namespace:=test_mujoco_pick', *options],
            stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        yield
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()


def call(node, client, request):
    response = client.call_async(request)
    rclpy.spin_until_future_complete(node, response, timeout_sec=5)
    assert response.done(), f'{client.srv_name} did not reply'
    return response.result()


def observe(node, client):
    result = call(node, client, ObservePickScene.Request())
    assert result.success, result.message
    position = result.cube_pose.position
    return (position.x, position.y, position.z), result.held


@pytest.mark.parametrize(('world', 'destination', 'expected'), [
    ('tabletop', ['--place', '.48', '.12', '.10'], (.48, .12, .10)),
    ('tabletop', ['--place-in-basket'], (-.65, .05, -.13032)),
    ('cafe_pick_place', ['--place-in-basket'], (-.65, .05, -.13032)),
], ids=['table', 'basket', 'cafe-basket'])
def test_moves_cube_to_measured_destination(tmp_path, monkeypatch, world, destination, expected):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros'))
    simulation_log = tmp_path / 'simulation.log'
    moveit_log = tmp_path / 'moveit.log'
    rclpy.init()
    node = rclpy.create_node('observer', namespace='test_mujoco_pick')
    try:
        observer = node.create_client(ObservePickScene, 'pick_scene/observe')
        grasp = node.create_client(SetBool, 'pick_scene/grasp')
        planning_scene = node.create_client(GetPlanningScene, 'get_planning_scene')
        apply_scene = node.create_client(ApplyPlanningScene, 'apply_planning_scene')
        grasp_requests = []
        released_on_open = []

        async def track_grasp(request, _response):
            grasp_requests.append(request.data)
            return await grasp.call_async(request)

        async def verify_release(request, _response):
            if any(obj.object.id == 'pick_cube' and obj.object.operation == CollisionObject.REMOVE
                   for obj in request.scene.robot_state.attached_collision_objects):
                result = await observer.call_async(ObservePickScene.Request())
                released_on_open.append(result.success and not result.held)
            return await apply_scene.call_async(request)

        callbacks = ReentrantCallbackGroup()
        node.create_service(SetBool, 'track_grasp', track_grasp, callback_group=callbacks)
        node.create_service(ApplyPlanningScene, 'verify_release', verify_release, callback_group=callbacks)
        # This test measures grasp and release. The lidar pipeline runs separately
        # so the motion tests can run on a headless host without hardware EGL.
        with launch(simulation_log, 'hsky_mujoco', 'mujoco_united.launch.py',
                    f'world:={world}', 'headless:=true', 'use_rviz:=false', 'use_lidar:=false',
                    'use_manipulator_control:=true', 'inertial_profile:=physical', 'top_accessory:=basket'):
            assert observer.wait_for_service(timeout_sec=30), simulation_log.read_text()
            assert grasp.wait_for_service(timeout_sec=10), simulation_log.read_text()
            with launch(moveit_log, 'hsky_moveit_config', 'move_group.launch.py',
                        'use_sim_time:=true', 'top_accessory:=basket'):
                assert planning_scene.wait_for_service(timeout_sec=30), moveit_log.read_text()
                initial, held = observe(node, observer)
                assert not held and math.dist(initial, (.48, -.12, .10)) < .005
                assert not call(node, grasp, SetBool.Request(data=True)).success

                command = [
                    'ros2', 'run', 'hsky_pick_place', 'pick_place',
                    '--namespace', node.get_namespace(), '--backend', 'mujoco',
                    '--pick', '.48', '-.12', '.10', *destination,
                    '--ros-args', '-r', 'pick_scene/grasp:=track_grasp',
                    '-r', 'apply_planning_scene:=verify_release',
                ]
                with ThreadPoolExecutor(max_workers=1) as worker:
                    task = worker.submit(subprocess.run, command, capture_output=True, text=True, timeout=65)
                    while not task.done():
                        rclpy.spin_once(node, timeout_sec=.1)
                    result = task.result()
                assert result.returncode == 0, result.stderr
                assert 'Placement verified: measured center' in result.stderr
                assert grasp_requests == [True], 'The task issued an explicit release request'
                assert released_on_open == [True], 'The cube remained welded after the gripper opened'

                final, held = observe(node, observer)
                assert not held and math.dist(final, expected) < .005, final
    finally:
        node.destroy_node()
        rclpy.shutdown()
