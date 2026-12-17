"""Exercise the Gazebo launcher executable with a synthetic GripperCommand controller."""

import os
import subprocess
import time
from uuid import uuid4

from control_msgs.action import GripperCommand
import pytest
import rclpy
from rclpy.action import ActionServer, GoalResponse


@pytest.mark.parametrize('outcome,message,timeout,position', [
    ('succeeded', 'Gripper initialization succeeded', 8.0, None),
    ('succeeded', 'Gripper initialization succeeded', 8.0, 0.30),
    ('rejected', 'rejected the goal', 8.0, None),
    ('aborted', 'Gripper initialization failed', 8.0, None),
    ('absent', 'Action Server not available', 9.0, None),
    ('unfinished', 'did not complete the initialization goal', 24.0, None),
])
def test_gripper_init_exit(outcome, message, timeout, position):
    executable = os.environ.get('GRIPPER_INIT_EXECUTABLE')
    if executable is None:
        pytest.skip('Use the configured CMake test or set GRIPPER_INIT_EXECUTABLE')

    rclpy.init()
    run_id = uuid4().hex
    node = rclpy.create_node(f'gripper_test_{run_id}')
    action = f'/gripper_test_{run_id}/gripper_cmd'
    received_goals = []

    def on_goal(request):
        received_goals.append((request.command.position, request.command.max_effort))
        return GoalResponse.REJECT if outcome == 'rejected' else GoalResponse.ACCEPT

    def complete_goal(goal):
        if outcome == 'aborted':
            goal.abort()
        else:
            goal.succeed()
        return GripperCommand.Result()

    server = None
    try:
        if outcome != 'absent':
            callbacks = {'goal_callback': on_goal}
            if outcome == 'unfinished':
                callbacks['handle_accepted_callback'] = lambda _goal: None
            server = ActionServer(node, GripperCommand, action, complete_goal, **callbacks)

        command = [executable, '--ros-args', '-p', f'action_topic:={action}']
        if position is not None:
            command.extend(['-p', f'position:={position}'])
        with subprocess.Popen(
            command,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        ) as process:
            deadline = time.monotonic() + timeout
            while process.poll() is None and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            exit_code = process.poll()
            if exit_code is None:
                process.kill()
            output, _ = process.communicate(timeout=3)
        assert exit_code == (0 if outcome == 'succeeded' else 1), output
        assert message in output
        expected = 0.68 if position is None else position
        assert received_goals == ([] if outcome == 'absent' else [(expected, 0.0)])
    finally:
        if server is not None:
            server.destroy()
        node.destroy_node()
        rclpy.shutdown()
