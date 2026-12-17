"""Check the running monitor's public ROS parameter contract."""

import os
from pathlib import Path
import subprocess
import sys
from uuid import uuid4

import pytest
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
import yaml


@pytest.fixture
def monitor(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '219')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    executable = Path(os.environ['TOPIC_RATE_MONITOR_EXECUTABLE'])
    assert executable.is_file(), f'Build and install the monitor before testing: {executable}'
    namespace = '/monitor_test_' + uuid4().hex[:12]
    parameters = tmp_path / 'parameters.yaml'
    parameters.write_text(yaml.safe_dump({
        '/**/topic_rate_monitor': {'ros__parameters': {
            'namespace': ' /robot_test/ ',
            'topics': [' input ', ' /other/output '],
            'redraw_table': False,
        }},
    }))
    context = Context()
    rclpy.init(args=[], context=context)
    node = rclpy.create_node('monitor_parameter_test', namespace=namespace, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    log_path = tmp_path / 'monitor.log'
    with log_path.open('w') as log:
        process = subprocess.Popen([
            sys.executable, str(executable), '--ros-args', '--params-file', str(parameters),
            '-r', '__ns:=' + namespace,
        ], stdout=log, stderr=subprocess.STDOUT, env=os.environ.copy())
        try:
            yield node, executor, process, log_path
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=3)
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=context)


def test_normalizes_and_keeps_own_startup_parameters(monitor):
    node, executor, process, log_path = monitor
    remote = node.get_namespace() + '/topic_rate_monitor'
    getter = node.create_client(GetParameters, remote + '/get_parameters')
    setter = node.create_client(SetParametersAtomically, remote + '/set_parameters_atomically')
    expected = {
        'namespace': 'robot_test', 'topics': ['input', '/other/output'],
        'refresh_period_sec': 1.0, 'window_sec': 5.0,
        'stale_after_sec': 2.0, 'discovery_period_sec': 1.0,
        'redraw_table': False, 'strip_namespace': True, 'topic_column_width': 48,
    }
    changed = {
        'namespace': 'another_robot', 'topics': ['another_topic'],
        'refresh_period_sec': 2.0, 'window_sec': 6.0,
        'stale_after_sec': 3.0, 'discovery_period_sec': 2.0,
        'redraw_table': True, 'strip_namespace': False, 'topic_column_width': 50,
    }
    try:
        assert getter.wait_for_service(timeout_sec=8), log_path.read_text()
        assert setter.wait_for_service(timeout_sec=3), log_path.read_text()

        def call(client, request):
            assert process.poll() is None, log_path.read_text()
            future = client.call_async(request)
            executor.spin_until_future_complete(future, timeout_sec=3)
            assert future.done(), 'Parameter request timed out:\n' + log_path.read_text()
            return future.result()

        def update(parameters):
            return call(setter, SetParametersAtomically.Request(
                parameters=[parameter.to_parameter_msg() for parameter in parameters])).result

        names = [*expected, 'use_sim_time']
        original = [Parameter(name, value=value).get_parameter_value()
                    for name, value in {**expected, 'use_sim_time': False}.items()]
        assert call(getter, GetParameters.Request(names=names)).values == original
        assert update([Parameter(name, value=value)
                       for name, value in expected.items()]).successful
        for name, value in changed.items():
            result = update([Parameter(name, value=value)])
            assert not result.successful, name
            assert 'restart' in result.reason, result.reason

        for parameter in (
            Parameter('redraw_table', value=0),
            Parameter('topic_column_width', value=48.0),
            Parameter('topics'),
        ):
            assert not update([parameter]).successful

        assert not update([
            Parameter('use_sim_time', value=True),
            Parameter('window_sec', value=6.0),
        ]).successful
        assert call(getter, GetParameters.Request(names=names)).values == original
        assert update([Parameter('use_sim_time', value=True)]).successful
        assert call(getter, GetParameters.Request(names=['use_sim_time'])).values[0].bool_value
    finally:
        node.destroy_client(setter)
        node.destroy_client(getter)
