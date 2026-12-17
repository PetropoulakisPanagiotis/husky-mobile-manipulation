"""Check client diagnostics against the status actually reached by a ROS action server."""
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import uuid

from action_msgs.msg import GoalStatus
from control_msgs.action import GripperCommand
from hsky_pick_place import cli
from hsky_pick_place import robot as robot_module
from hsky_moveit_config.srv import ClaimPickTask
from hsky_pick_place.geometry import close_position
from hsky_pick_place.robot import PickPlace
from hsky_sim_interfaces.srv import ObservePickScene
from std_msgs.msg import String
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions


@pytest.mark.parametrize('scenario', [
    'success', 'late_ack', 'result_timeout', 'cancel_rejected', 'operator_interrupt',
    'interrupt_before_send', 'interrupt_after_send', 'interrupt_during_ros_conversion',
    'close_contact_aborted', 'close_contact_succeeded', 'close_jammed', 'open_jammed',
])
def test_action_terminal_state(scenario, monkeypatch):
    namespace = '/grasp_test_' + uuid.uuid4().hex
    args = cli.arguments(f'--namespace {namespace} --backend mujoco --pick .4 0 .1 '
                            '--place .4 .1 .1'.split())
    monkeypatch.setattr(robot_module, 'GOAL_ACK_TIMEOUT', .25)
    monkeypatch.setattr(robot_module, 'CANCEL_TIMEOUT', 1.)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    client = PickPlace(args)
    # Exercise the position tolerance without requiring a running simulator.
    monkeypatch.setattr(client, 'observe_scene', lambda: ObservePickScene.Response(success=True, pad_contact=False))
    controller = rclpy.create_node('controller', namespace=namespace)
    allow_finish = threading.Event()
    started = threading.Event()
    goals = []

    def accept_goal(_request):
        if scenario == 'late_ack':
            time.sleep(.6)
        return GoalResponse.ACCEPT

    def execute(goal):
        goals.append(goal)
        started.set()
        if scenario.startswith(('close_', 'open_')):
            if scenario == 'close_contact_succeeded':
                goal.succeed()
            else:
                goal.abort()
            error = .06 if scenario == 'close_jammed' else .018
            return GripperCommand.Result(reached_goal=False, stalled=True,
                                         position=abs(goal.request.command.position - error))
        if scenario == 'operator_interrupt':
            # No feedback wakes the client before this goal would finish normally.
            time.sleep(.2)
            os.kill(os.getpid(), signal.SIGINT)
        finish_at = time.monotonic() + 1.
        while not allow_finish.wait(.01):
            if goal.is_cancel_requested:
                goal.canceled()
                return GripperCommand.Result()
            if scenario == 'success' or (scenario == 'operator_interrupt' and time.monotonic() >= finish_at):
                break
        goal.succeed()
        return GripperCommand.Result(reached_goal=True)

    def cancel_goal(_goal):
        return CancelResponse.REJECT if scenario == 'cancel_rejected' else CancelResponse.ACCEPT

    server = ActionServer(controller, GripperCommand, 'gripper_controller/gripper_cmd', execute,
                          callback_group=ReentrantCallbackGroup(), goal_callback=accept_goal,
                          cancel_callback=cancel_goal)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(controller)
    worker = threading.Thread(target=executor.spin)
    worker.start()
    try:
        assert client.gripper.wait_for_server(timeout_sec=5)
        if scenario == 'interrupt_during_ros_conversion':
            spin = rclpy.spin_once

            def take_response(node, **kwargs):
                if started.is_set():
                    monkeypatch.setattr(rclpy, 'spin_once', spin)
                    raise SystemError('take_response returned with an exception set') from KeyboardInterrupt()
                return spin(node, **kwargs)

            monkeypatch.setattr(rclpy, 'spin_once', take_response)
        if scenario in ('interrupt_before_send', 'interrupt_after_send'):
            send = client.gripper.send_goal_async
            goal_ids = []

            def interrupt_send(goal, *, goal_uuid):
                goal_ids.append(str(uuid.UUID(bytes=bytes(goal_uuid.uuid))))
                if scenario == 'interrupt_after_send':
                    send(goal, goal_uuid=goal_uuid)
                raise KeyboardInterrupt()

            monkeypatch.setattr(client.gripper, 'send_goal_async', interrupt_send)
        if scenario.startswith(('close_', 'open_')):
            target = 0. if scenario == 'open_jammed' else close_position(.04)
            if 'contact' in scenario:
                client.fingers(target)
            else:
                with pytest.raises(RuntimeError, match='gripper did not reach'):
                    client.fingers(target)
            assert len(goals) == 1
        elif scenario == 'success':
            assert client.action(client.gripper, GripperCommand.Goal(), 2).reached_goal
            assert goals[0].status == GoalStatus.STATUS_SUCCEEDED
        else:
            message = ('execution state unknown' if scenario in ('cancel_rejected', 'interrupt_before_send')
                       else 'server confirmed terminal status CANCELED')
            with pytest.raises(RuntimeError, match=message) as error:
                client.action(client.gripper, GripperCommand.Goal(), 3. if scenario == 'operator_interrupt' else .15)
            if scenario == 'interrupt_before_send':
                assert goal_ids[0] in str(error.value)
                assert not started.is_set()
                return
            if scenario == 'operator_interrupt':
                assert 'interrupted' in str(error.value)
            assert started.is_set()
            assert str(uuid.UUID(bytes=bytes(goals[0].goal_id.uuid))) in str(error.value)
            assert goals[0].status == (GoalStatus.STATUS_EXECUTING if scenario == 'cancel_rejected'
                                       else GoalStatus.STATUS_CANCELED)
            if scenario == 'result_timeout':
                # Run the documented recovery command against the actual action server.
                guide = (Path(__file__).resolve().parents[1] / 'README.md').read_text()
                example = next(block for block in guide.split('```bash\n')[1:]
                               if block.startswith('action='))
                echo = example.split('```', 1)[0].split('\n', 2)[2]
                goal_id = uuid.UUID(bytes=bytes(goals[0].goal_id.uuid))
                checked = subprocess.run(['bash', '-c', echo], capture_output=True, text=True, timeout=12,
                                         env={**os.environ, 'action': namespace + '/gripper_controller/gripper_cmd',
                                              'goal': str(goal_id)})
                assert checked.returncode == 0 and 'status: 5' in checked.stdout, checked.stderr + checked.stdout
    finally:
        allow_finish.set()
        executor.shutdown()
        worker.join(timeout=3)
        server.destroy()
        controller.destroy_node()
        client.destroy_node()
        rclpy.shutdown()


def test_task_owner_restart_and_abandoned_session(tmp_path):
    from ament_index_python.packages import get_package_prefix

    script = Path(get_package_prefix('hsky_pick_place')) / 'lib/hsky_pick_place/pick_place'
    namespace = '/owner_' + uuid.uuid4().hex
    args = cli.arguments(['--namespace', namespace, '--backend', 'mujoco', '--resume-place', '--place-in-basket'])
    owner = Path(get_package_prefix('hsky_moveit_config')) / 'lib/hsky_moveit_config/pick_task_owner'
    command = [str(owner), '--ros-args', '-r', '__ns:=' + namespace]
    robot_env = {**os.environ, 'XDG_CACHE_HOME': str(tmp_path)}
    server = subprocess.Popen(command, env=robot_env)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    first, other = PickPlace(args), PickPlace(args)
    abandoned = None
    try:
        first.claim_task()
        duplicate = subprocess.run(command, env=robot_env, capture_output=True, text=True, timeout=8)
        assert duplicate.returncode and 'already running' in duplicate.stderr
        server.kill()
        server.wait(timeout=5)
        server = subprocess.Popen(command, env=robot_env)
        with pytest.raises(RuntimeError, match='Another pick-and-place task'):
            other.claim_task()

        # Release explicitly while the old publisher remains on the graph.
        first.release_task()
        other.claim_task()
        other.release_task()
        log = tmp_path / 'abandoned.log'
        with log.open('w') as output:
            abandoned = subprocess.Popen([
                str(script), '--namespace', namespace, '--backend', 'mujoco', '--resume-place', '--place-in-basket'],
                stdout=output, stderr=subprocess.STDOUT)
        deadline = time.monotonic() + ClaimPickTask.Request.DISCOVERY_WINDOW_S
        while 'Pick-and-place task acquired' not in log.read_text():
            assert abandoned.poll() is None and time.monotonic() < deadline
            time.sleep(.05)
        abandoned.kill()
        abandoned.wait(timeout=5)

        session = uuid.uuid4().hex
        request = ClaimPickTask.Request(session=session)
        other.create_publisher(String, request.SESSION_PREFIX + session, 1)
        deadline = time.monotonic() + request.DISCOVERY_WINDOW_S
        while time.monotonic() < deadline:
            response = other.result(other.task_owner.call_async(request), 2)
            if response.status == response.GRANTED:
                break
            time.sleep(.1)
        else:
            pytest.fail('A claim from a dead operator still blocks the robot after discovery')
        request.release = True
        assert other.result(other.task_owner.call_async(request), 2).status == response.RELEASED
    finally:
        if abandoned is not None and abandoned.poll() is None:
            abandoned.kill()
            abandoned.wait(timeout=5)
        first.destroy_node()
        other.destroy_node()
        rclpy.shutdown()
        if server.poll() is None:
            server.send_signal(signal.SIGINT)
            server.wait(timeout=5)
