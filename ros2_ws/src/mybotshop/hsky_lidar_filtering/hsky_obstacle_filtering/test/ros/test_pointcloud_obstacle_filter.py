"""Exercise the installed PointCloud2 entry through its public ROS interface."""

from contextlib import contextmanager
import os
from pathlib import Path
import struct
import subprocess
import time
from uuid import uuid4

from ament_index_python.packages import get_package_prefix
import pytest
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
import yaml


ENVELOPE = {
    'envelope.min': [-0.610, -0.335, 0.0],
    'envelope.max': [0.500, 0.335, 1.310],
}


@pytest.fixture
def ros_client(monkeypatch):
    # Keep this subprocess and its test client away from navigation runs.
    monkeypatch.setenv('ROS_DOMAIN_ID', '217')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    context = Context()
    rclpy.init(args=[], context=context)
    node = rclpy.create_node(
        'obstacle_filter_test', namespace='/obstacle_test_' + uuid4().hex[:12],
        context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        yield node, executor
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)


@pytest.fixture
def filter_process(tmp_path, ros_client):
    ros_node, _ = ros_client
    executable = Path(get_package_prefix('hsky_obstacle_filtering')) / (
        'lib/hsky_obstacle_filtering/pointcloud_obstacle_filter_node')
    assert executable.is_file(), f'Build and install the package before testing: {executable}'

    @contextmanager
    def start(parameters, *extra_args):
        case = tmp_path / uuid4().hex
        case.mkdir()
        params_file = case / 'parameters.yaml'
        params_file.write_text(yaml.safe_dump({
            '/**/pointcloud_obstacle_filter': {'ros__parameters': {
                'input_topic': 'input', 'output_topic': 'output', **parameters,
            }},
        }))
        log_path = case / 'process.log'
        with log_path.open('w') as log:
            process = subprocess.Popen([
                str(executable), '--ros-args', '--params-file', str(params_file),
                '-r', '__ns:=' + ros_node.get_namespace(),
                *extra_args,
            ], stdout=log, stderr=subprocess.STDOUT, env=os.environ.copy())
            try:
                yield process, log_path
            finally:
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=3)
    return start


@pytest.mark.parametrize('wire_order', ['<', '>'])
def test_removes_envelope_roi_and_height_before_centroid_voxel(ros_client, filter_process, wire_order):
    ros_node, executor = ros_client
    publisher = ros_node.create_publisher(PointCloud2, 'input', qos_profile_sensor_data)
    received = []
    subscription = ros_node.create_subscription(
        PointCloud2, 'output', received.append, qos_profile_sensor_data)
    points = [
        (0.0, 0.0, 0.2),     # Envelope
        (6.0, 0.0, 0.2),     # ROI
        (1.0, 0.0, 0.05),    # Below Height
        (1.0, 0.0, 2.1),     # Above Height
        (1.01, 0.0, 0.2),
        (1.02, 0.0, 0.2),
        (0.52, 0.0, 0.2),    # Outside nominal body and inside planning StopZone
    ]
    cloud = PointCloud2()
    cloud.header.frame_id = 'base_footprint'
    cloud.header.stamp.sec = 12
    cloud.header.stamp.nanosec = 3456
    cloud.height = 1
    cloud.width = len(points)
    cloud.fields = [PointField(name=name, offset=index * 4, datatype=PointField.FLOAT32, count=1)
                    for index, name in enumerate(('x', 'y', 'z'))]
    cloud.point_step = 12
    cloud.row_step = cloud.point_step * cloud.width
    cloud.is_bigendian = wire_order == '>'
    cloud.data = b''.join(struct.pack(wire_order + 'fff', *point) for point in points)
    cloud.is_dense = True
    try:
        with filter_process(ENVELOPE) as (process, log_path):
            deadline = time.monotonic() + 8
            while not received and time.monotonic() < deadline:
                assert process.poll() is None, log_path.read_text()
                publisher.publish(cloud)
                executor.spin_once(timeout_sec=0.05)
            assert received, 'No Obstacle Cloud received:\n' + log_path.read_text()
            output = received[0]
            assert output.header == cloud.header
            assert output.width * output.height == 2
            fields = {field.name: field.offset for field in output.fields}
            byte_order = '>' if output.is_bigendian else '<'
            points = [tuple(
                struct.unpack_from(byte_order + 'f', output.data, base + fields[name])[0]
                for name in ('x', 'y', 'z')
            ) for base in range(0, output.row_step, output.point_step)]
            close, far = sorted(points)
            assert close == pytest.approx((0.52, 0.0, 0.2), abs=1e-6)
            assert far == pytest.approx((1.015, 0.0, 0.2), abs=1e-6)
    finally:
        ros_node.destroy_subscription(subscription)
        ros_node.destroy_publisher(publisher)


def test_requires_shared_envelope_and_valid_cleanup_bounds(filter_process):
    cases = [
        ({}, 'Shared envelope.min/max'),
        ({**ENVELOPE, 'cleanup.roi.min': [10.0, 0.0, 0.0]}, 'ROI bounds'),
    ]
    for parameters, reason in cases:
        with filter_process(parameters) as (process, log_path):
            assert process.wait(timeout=5) != 0, 'Invalid configuration unexpectedly started'
            assert reason in log_path.read_text()


def test_rejects_input_output_alias_after_namespacing_and_remapping(ros_client, filter_process):
    ros_node, _ = ros_client
    cases = [
        ({**ENVELOPE, 'output_topic': ros_node.get_namespace() + '/input'}, ()),
        (ENVELOPE, ('-r', 'output:=input')),
    ]
    for parameters, remaps in cases:
        with filter_process(parameters, *remaps) as (process, log_path):
            assert process.wait(timeout=5) == 1
            assert 'input and output must resolve to distinct topics' in log_path.read_text()


def test_ignores_disabled_stage_values_and_rejects_enabled_values(ros_client, filter_process):
    ros_node, executor = ros_client
    nan = float('nan')
    inactive = {
        **ENVELOPE,
        'cleanup.roi.enabled': False,
        'cleanup.roi.min': [0.0],       # Wrong length, still a typed double array in YAML
        'cleanup.roi.max': [nan],
        'cleanup.height.enabled': False,
        'cleanup.height.min': nan,
        'cleanup.height.max': nan,
        'cleanup.voxel.enabled': False,
        'cleanup.voxel.leaf_size': nan,
        'cleanup.voxel.min_points': -(2**63),
    }
    with filter_process(inactive) as (process, log_path):
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            assert process.poll() is None, log_path.read_text()
            if ('pointcloud_obstacle_filter', ros_node.get_namespace()) in ros_node.get_node_names_and_namespaces():
                break
            executor.spin_once(timeout_sec=0.05)
        else:
            pytest.fail('Disabled stages prevented node startup:\n' + log_path.read_text())
    for stage, reason in (
        ('roi', 'cleanup.roi.min/max'),
        ('height', 'Height bounds'),
        ('voxel', 'cleanup.voxel.min_points'),
    ):
        with filter_process({**inactive, f'cleanup.{stage}.enabled': True}) as (process, log_path):
            assert process.wait(timeout=5) != 0, f'Invalid enabled {stage} unexpectedly started'
            assert reason in log_path.read_text()


def test_keeps_own_startup_parameters_and_preserves_ros_clock_policy(ros_client, filter_process):
    ros_node, executor = ros_client
    remote = ros_node.get_namespace() + '/pointcloud_obstacle_filter'
    getter = ros_node.create_client(GetParameters, remote + '/get_parameters')
    setter = ros_node.create_client(SetParametersAtomically, remote + '/set_parameters_atomically')
    expected = {
        'input_topic': 'input', 'output_topic': 'output', 'filter_frame': 'base_footprint',
        **ENVELOPE,
        'cleanup.roi.enabled': True,
        'cleanup.roi.min': [-3.0, -3.0, -0.5],
        'cleanup.roi.max': [5.0, 3.0, 2.5],
        'cleanup.height.enabled': True,
        'cleanup.height.min': 0.10,
        'cleanup.height.max': 2.00,
        'cleanup.voxel.enabled': True,
        'cleanup.voxel.leaf_size': 0.05,
        'cleanup.voxel.min_points': 1,
    }
    changed = {
        'input_topic': 'another_input', 'output_topic': 'another_output', 'filter_frame': 'map',
        'envelope.min': [-0.8, -0.5, 0.0], 'envelope.max': [0.7, 0.5, 1.4],
        'cleanup.roi.enabled': False,
        'cleanup.roi.min': [-4.0, -3.0, -0.5], 'cleanup.roi.max': [6.0, 3.0, 2.5],
        'cleanup.height.enabled': False,
        'cleanup.height.min': 0.2, 'cleanup.height.max': 3.0,
        'cleanup.voxel.enabled': False,
        'cleanup.voxel.leaf_size': 0.1, 'cleanup.voxel.min_points': 2,
    }
    try:
        with filter_process(ENVELOPE) as (process, log_path):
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

            # Static ROS types and undeclaration remain subject to native checks.
            for parameter in (
                Parameter('cleanup.roi.enabled', value=1),
                Parameter('cleanup.voxel.min_points', value=1.0),
                Parameter('input_topic'),
            ):
                assert not update([parameter]).successful

            # No member of a rejected atomic batch may become visible in ROS.
            result = update([
                Parameter('use_sim_time', value=True),
                Parameter('cleanup.voxel.leaf_size', value=0.1),
            ])
            assert not result.successful
            assert call(getter, GetParameters.Request(names=names)).values == original
            assert update([Parameter('use_sim_time', value=True)]).successful
            assert call(getter, GetParameters.Request(names=['use_sim_time'])).values[0].bool_value
    finally:
        ros_node.destroy_client(setter)
        ros_node.destroy_client(getter)
