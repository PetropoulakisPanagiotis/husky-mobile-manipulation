"""Verify that a wall in the MuJoCo world appears at the same place in the RViz obstacle cloud."""

from collections import deque
import math
import os
import signal
import struct
import subprocess
import time
import uuid
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_path
from geometry_msgs.msg import Point, PointStamped
from hsky_mujoco.odom_math import world_to_body
from mujoco_ros2_control_msgs.msg import FreeJointState
from mujoco_ros2_control_msgs.srv import ResetWorld, SetPause
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rosgraph_msgs.msg import Clock
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformListener
from tf2_msgs.msg import TFMessage


def assert_wall_in_raw_scan(points, transform, wall_x):
    wall_y = []
    for x, y, z in points:
        if not all(map(math.isfinite, (x, y, z))):
            continue
        point = PointStamped(point=Point(x=x, y=y, z=z))
        p = do_transform_point(point, transform).point
        if abs(p.x - wall_x) < 0.04 and abs(p.y) < 1.21:
            wall_y.append(p.y)
    assert wall_y and max(wall_y) - min(wall_y) > 0.5


def scan_points(scan):
    for i in range(0, len(scan.ranges), 8):
        distance = scan.ranges[i]
        if scan.range_min <= distance <= scan.range_max:
            angle = scan.angle_min + i * scan.angle_increment
            yield distance * math.cos(angle), distance * math.sin(angle), 0.


def stamp_key(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def assert_odom_matches(odom, source, transform, mode):
    assert odom.header == source.header == transform.header
    assert odom.header.frame_id == 'odom'
    assert odom.child_frame_id == source.child_frame_id == transform.child_frame_id == 'base_forward_link'
    assert odom.pose == source.pose
    pose = odom.pose.pose
    assert (transform.transform.translation.x, transform.transform.translation.y,
            transform.transform.translation.z) == pytest.approx((pose.position.x, pose.position.y, pose.position.z))
    assert transform.transform.rotation == pose.orientation
    if mode == 'wheel':
        assert odom == source
    else:
        q = pose.orientation
        v = source.twist.twist.linear
        actual = odom.twist.twist.linear
        assert (actual.x, actual.y, actual.z) == pytest.approx(
            world_to_body((q.x, q.y, q.z, q.w), (v.x, v.y, v.z)))
        assert odom.twist.twist.angular == source.twist.twist.angular


def call_service(node, service_type, name, request):
    client = node.create_client(service_type, name)
    try:
        assert client.wait_for_service(timeout_sec=5.), name
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
        assert future.done(), name
        response = future.result()
        if hasattr(response, 'success'):
            assert response.success, response.message
        return response
    finally:
        node.destroy_client(client)


def assert_default_headless_mux_graph(node, namespace):
    """Check actual default command endpoints without moving the test robot."""
    ns = '/' + namespace
    output = ns + '/platform/cmd_vel_unstamped'
    inputs = ('navigation_controller/cmd_vel', 'cmd_vel', 'keyboard_teleop/cmd_vel',
              'gazebo_teleop/cmd_vel', 'joy_teleop/cmd_vel', 'safety/cmd_vel')
    mux = ('twist_mux', ns)
    controller = ('platform_velocity_controller', ns)

    def endpoints(get_info, topic):
        return [(p.node_name, p.node_namespace) for p in get_info(topic)]

    deadline = time.monotonic() + 5.
    while True:
        publishers = endpoints(node.get_publishers_info_by_topic, output)
        subscribers = endpoints(node.get_subscriptions_info_by_topic, output)
        input_subscribers = {topic: endpoints(node.get_subscriptions_info_by_topic, ns + '/' + topic)
                             for topic in inputs}
        if (mux in publishers and controller in subscribers
                and all(mux in subscribers for subscribers in input_subscribers.values())):
            break
        if time.monotonic() >= deadline:
            pytest.fail(f'Incomplete mux graph: {publishers=}, {subscribers=}, {input_subscribers=}')
        rclpy.spin_once(node, timeout_sec=0.05)

    assert publishers == [mux], f'Unexpected direct command publisher: {publishers}'
    names = node.get_node_names_and_namespaces()
    assert ('drive_panel', ns) not in names
    assert ('rviz2', ns) not in names


def exercise_pause_reset(node, namespace, clocks, raw, canonical, base_tf):
    # The pinned bridge owns these services and preserves the simulation clock on reset.
    prefix = f'/{namespace}/mujoco_ros2_control_node'
    call_service(node, SetPause, prefix + '/set_pause', SetPause.Request(paused=True))

    def spin_for(duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.03)

    spin_for(0.3)  # Drain messages already queued when the service completed.
    paused_time = stamp_key(clocks[-1])
    last_odom_time = stamp_key(canonical[-1].header.stamp)
    spin_for(0.3)
    assert stamp_key(clocks[-1]) == paused_time
    assert stamp_key(canonical[-1].header.stamp) == last_odom_time

    # Use a nonzero roll/pitch/yaw and a world pose away from the test wall.
    # Reset in free space to avoid terrain contact altering the initial orientation immediately.
    state = FreeJointState(name='base_forward_link')
    state.pose.pose.position.x = -1.5
    state.pose.pose.position.z = 0.8
    r, p, y = 0.15, -0.2, 0.4
    cr, sr = math.cos(r/2), math.sin(r/2)
    cp, sp = math.cos(p/2), math.sin(p/2)
    cy, sy = math.cos(y/2), math.sin(y/2)
    q = state.pose.pose.orientation
    q.x, q.y, q.z, q.w = (sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
                          cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy)
    state.twist.twist.linear.y = 0.2
    state.twist.twist.angular.z = 0.1
    request = ResetWorld.Request()
    request.state_overrides.free_joints = [state]
    call_service(node, ResetWorld, prefix + '/reset_world', request)
    call_service(node, SetPause, prefix + '/set_pause', SetPause.Request(paused=False))
    deadline = time.monotonic() + 5.
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        raw_by_stamp = {stamp_key(msg.header.stamp): msg for msg in raw}
        tf_by_stamp = {stamp_key(msg.header.stamp): msg for msg in base_tf}
        for msg in reversed(canonical):
            stamp = stamp_key(msg.header.stamp)
            pose = msg.pose.pose
            # The first advancing stamp after reset must preserve the world pose,
            # not normalize it or synthesize a finite-difference velocity spike.
            if (stamp > max(paused_time, last_odom_time) and stamp in raw_by_stamp and stamp in tf_by_stamp
                    and abs(pose.position.x + 1.5) < 0.1):
                assert_odom_matches(msg, raw_by_stamp[stamp], tf_by_stamp[stamp], 'ground_truth')
                actual_q = pose.orientation
                assert abs(q.x*actual_q.x + q.y*actual_q.y + q.z*actual_q.z + q.w*actual_q.w) > 0.98
                assert all(abs(v) < 5. for v in (msg.twist.twist.linear.x, msg.twist.twist.linear.y,
                                                 msg.twist.twist.linear.z))
                return
    pytest.fail('No matching world-referenced odometry/TF after paused reset and resume')


@pytest.mark.skipif(os.environ.get('HSKY_ENABLE_MUJOCO') != '1', reason='requires MuJoCo overlay')
@pytest.mark.parametrize(('world', 'wall_x', 'odom_mode', 'backend', 'sigma'), [
    ('wall', 2., 'ground_truth', 'gpu', 0.01),
    ('cafe', 4.18, 'ground_truth', 'gpu', 0.01),
    ('wall', 2., 'wheel', 'gpu', 0.01),
    ('wall', 2., 'ground_truth', 'cpu', 0.01),
    ('wall', 2., 'ground_truth', 'cpu', 0.),
    ('wall', 2., 'ground_truth', 'gpu', 0.),
])
def test_wall_in_filtered_cloud(tmp_path, monkeypatch, world, wall_x, odom_mode, backend, sigma):
    scene = world
    if world == 'wall':
        share = get_package_share_path('hsky_mujoco')
        fixture = ET.Element('mujocoinclude')
        ET.SubElement(fixture, 'include', file=str(share / 'worlds/ground.xml'))
        ET.SubElement(ET.SubElement(fixture, 'worldbody'), 'geom', name='wall', type='box',
                      pos='2.05 0 0.6', size='0.05 1.2 0.6')
        scene = tmp_path / 'wall.xml'
        ET.ElementTree(fixture).write(scene)
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros'))
    monkeypatch.setenv('XDG_CACHE_HOME', str(tmp_path / 'cache'))
    # Keep /clock private. Small DDS packets also work on WSL loopback, where
    # fragmented UDP datagrams can disappear before a best-effort reader sees them.
    monkeypatch.setenv('CYCLONEDDS_URI', (
        '<CycloneDDS><Domain><General><MaxMessageSize>1400B</MaxMessageSize>'
        '<FragmentSize>1280B</FragmentSize></General>'
        f'<Discovery><Tag>{uuid.uuid4().hex}</Tag>'
        '<ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex>'
        '</Discovery></Domain></CycloneDDS>'))

    rclpy.init()
    namespace = 'lidar_gt' if odom_mode == 'ground_truth' else 'lidar_wheel'
    node = rclpy.create_node('observer', namespace=namespace, cli_args=[
        '--ros-args', '-r', '/tf:=tf', '-r', '/tf_static:=tf_static'])
    tf = Buffer()
    tf_listener = TransformListener(tf, node)
    received = {}
    for topic, message_type in [
        ('ouster/points_raw', PointCloud2), ('ouster/points_self_filtered', PointCloud2),
        ('ouster/points_downsampled', PointCloud2),
        ('hokuyo/scan_raw', LaserScan), ('hokuyo/scan_self_filtered', LaserScan),
        ('fused/points_obstacles', PointCloud2),
    ]:
        node.create_subscription(message_type, 'sensors/lidar/' + topic,
                                 lambda msg, key=topic: received.update({key: msg}), qos_profile_sensor_data)

    # Keep a short history: scans, controller state, and TF arrive asynchronously.
    raw, wheel, canonical, base_tf = (deque(maxlen=400) for _ in range(4))
    scan_stamps = {f: deque(maxlen=40) for f in ('os_lidar', 'front_hokuyo_link')}
    for topic, queue in [('simulator/floating_base_state', raw), ('platform/odom', wheel),
                         ('localization/odometry', canonical)]:
        node.create_subscription(Odometry, topic, queue.append, 100)
    node.create_subscription(TFMessage, 'tf', lambda msg: base_tf.extend(
        t for t in msg.transforms if t.header.frame_id == 'odom' and t.child_frame_id == 'base_forward_link'), 100)
    for topic, cls, frame in [('ouster/points_raw', PointCloud2, 'os_lidar'),
                              ('hokuyo/scan_raw', LaserScan, 'front_hokuyo_link')]:
        node.create_subscription(cls, 'sensors/lidar/' + topic,
                                 lambda msg, f=frame: scan_stamps[f].append(msg.header.stamp),
                                 qos_profile_sensor_data)
    clocks = deque(maxlen=2)
    node.create_subscription(Clock, '/clock', lambda msg: clocks.append(msg.clock), qos_profile_sensor_data)

    def matching_sample():
        source = raw if odom_mode == 'ground_truth' else wheel
        source_by_stamp = {stamp_key(msg.header.stamp): msg for msg in source}
        tf_by_stamp = {stamp_key(t.header.stamp): t for t in base_tf}
        for msg in reversed(canonical):
            stamp = stamp_key(msg.header.stamp)
            if stamp in source_by_stamp and stamp in tf_by_stamp and stamp > 0:
                return msg, source_by_stamp[stamp], tf_by_stamp[stamp]
        return None

    log = tmp_path / 'launch.log'
    try:
        with log.open('w') as stream:
            sim = subprocess.Popen(
                ['ros2', 'launch', 'hsky_mujoco', 'mujoco_united.launch.py',
                 f'namespace:={namespace}', 'headless:=true', 'use_rviz:=false', f'world:={scene}',
                 f'odom_mode:={odom_mode}', f'lidar_backend:={backend}',
                 f'lidar_noise_stddev:={sigma}', 'lidar_noise_seed:=42'],
                stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                deadline = time.monotonic() + (80 if backend == 'cpu' else 40)
                while time.monotonic() < deadline and sim.poll() is None:
                    rclpy.spin_once(node, timeout_sec=0.1)
                    cloud = received.get('fused/points_obstacles')
                    frames = ('os_lidar', 'front_hokuyo_link')
                    match = matching_sample()
                    if (len(received) == 6 and cloud.width and received['ouster/points_downsampled'].width
                            and raw and wheel and match and clocks
                            and all(tf.can_transform('base_footprint', frame, Time()) for frame in frames)
                            and all(any(stamp_key(stamp) > 0 and tf.can_transform('odom', frame, Time.from_msg(stamp))
                                        for stamp in scan_stamps[frame]) for frame in frames)
                            and tf.can_transform('odom', 'os_lidar', Time.from_msg(
                                received['ouster/points_downsampled'].header.stamp))):
                        poses = {f: tf.lookup_transform('base_footprint', f, Time()) for f in frames}
                        break
                else:
                    pytest.fail(f'Received {list(received)}, raw/wheel/canonical/TF counts: '
                                f'{len(raw)}/{len(wheel)}/{len(canonical)}/{len(base_tf)}\n{log.read_text()[-5000:]}')
                assert_odom_matches(*match, odom_mode)
                assert_default_headless_mux_graph(node, namespace)
                # Verify the configured publisher and actual noise parameters on
                # the bridge node, and exclude duplicate raw topic publishers.
                instance = 'gpu_lidars' if backend == 'gpu' else 'lidars'
                prefix = f'mujoco_plugins.{instance}'
                names = [prefix + '.type']
                for sensor in ('ouster', 'hokuyo'):
                    names.extend([f'{prefix}.{sensor}.noise_stddev', f'{prefix}.{sensor}.noise_seed'])
                noise_params = call_service(node, GetParameters, f'/{namespace}/mujoco_ros2_control_node/get_parameters',
                                            GetParameters.Request(names=names)).values
                assert noise_params[0].string_value == 'hsky_mujoco/' + backend.capitalize() + 'LidarPublisher'
                for index in (1, 3):
                    assert noise_params[index].double_value == pytest.approx(sigma)
                    assert noise_params[index + 1].integer_value == 42
                for topic in ('ouster/points_raw', 'hokuyo/scan_raw'):
                    assert len(node.get_publishers_info_by_topic(f'/{namespace}/sensors/lidar/{topic}')) == 1
                # The controller advertises TF even when disabled; check its actual parameter,
                # plus the adapter publisher and the emitted edge (not total TF publisher count).
                params = call_service(node, GetParameters, f'/{namespace}/platform_velocity_controller/get_parameters',
                                      GetParameters.Request(names=['enable_odom_tf']))
                assert params.values[0].bool_value == (odom_mode == 'wheel')
                assert not node.get_publishers_info_by_topic('/simulator/floating_base_state')
                assert len(node.get_publishers_info_by_topic(f'/{namespace}/localization/odometry')) == 1
                adapter_tf = [p for p in node.get_publishers_info_by_topic(f'/{namespace}/tf')
                              if p.node_name == 'gt_odom_to_tf']
                assert len(adapter_tf) == int(odom_mode == 'ground_truth')
                # Freeze the original cloud/scan data before teleporting the robot.
                original_received = received.copy()
                if world == 'wall' and odom_mode == 'ground_truth' and backend == 'gpu' and sigma == 0.01:
                    # No spawn override: the original root position/orientation are preserved.
                    pose = match[0].pose.pose
                    assert abs(pose.position.x) < 0.06 and abs(pose.position.y) < 0.06
                    assert abs(pose.position.z - 0.145) < 0.06
                    assert abs(pose.orientation.w) > math.cos(0.06 / 2)
                    exercise_pause_reset(node, namespace, clocks, raw, canonical, base_tf)
                received = original_received
            finally:
                sim.send_signal(signal.SIGINT)
                try:
                    sim.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(sim.pid, signal.SIGKILL)
                    sim.wait()
                    raise
    finally:
        tf_listener.unregister()
        node.destroy_node()
        rclpy.shutdown()

    ouster = received['ouster/points_raw']
    hokuyo = received['hokuyo/scan_raw']
    assert ouster.header.frame_id == 'os_lidar'
    assert hokuyo.header.frame_id == 'front_hokuyo_link'
    assert all(Time.from_msg(msg.header.stamp).nanoseconds > 0 for msg in (ouster, hokuyo))
    assert (ouster.width, ouster.height, ouster.point_step, ouster.row_step) == (1024, 32, 12, 12288)
    assert len(ouster.data) == ouster.row_step * ouster.height
    assert [(f.name, f.offset, f.datatype, f.count) for f in ouster.fields] == [
        (axis, idx * 4, PointField.FLOAT32, 1) for idx, axis in enumerate('xyz')]
    for key in ('ouster/points_self_filtered', 'ouster/points_downsampled'):
        filtered = received[key]
        assert filtered.header.frame_id == ouster.header.frame_id
        assert stamp_key(filtered.header.stamp) > 0
        assert filtered.fields == ouster.fields and filtered.point_step == 12
    # The same projection and unique full-circle columns must hold for both
    # raycasters, including noisy scans (noise is radial, not angular).
    xyz = struct.Struct(('>' if ouster.is_bigendian else '<') + 'fff')
    valid = 0
    for row in range(ouster.height):
        pitch = -math.pi / 4 + row * (math.pi / 2) / (ouster.height - 1)
        for col in range(ouster.width):
            x, y, z = xyz.unpack_from(ouster.data, row * ouster.row_step + col * ouster.point_step)
            if not all(map(math.isfinite, (x, y, z))):
                assert all(map(math.isnan, (x, y, z)))
                continue
            valid += 1
            r = math.sqrt(x*x + y*y + z*z)
            assert .3 - 1e-6 <= r <= 50. + 1e-5
            yaw = -math.pi + col * 2 * math.pi / ouster.width
            assert (x/r, y/r, z/r) == pytest.approx((math.cos(yaw)*math.cos(pitch),
                math.sin(yaw)*math.cos(pitch), math.sin(pitch)), abs=3e-6)
    assert valid > 700
    assert len(hokuyo.ranges) == 1081
    assert hokuyo.time_increment == 0.0
    assert all(r == -1. or hokuyo.range_min <= r <= hokuyo.range_max for r in hokuyo.ranges)
    assert (hokuyo.angle_min, hokuyo.angle_max, hokuyo.angle_increment) == pytest.approx(
        (-3 * math.pi / 4, 3 * math.pi / 4, math.pi / 720))
    assert (hokuyo.range_min, hokuyo.range_max, hokuyo.scan_time) == pytest.approx((0.06, 20., 0.025))
    if world == 'wall':
        # Check each sensor independently before self-filtering and fusion can hide a bad pose.
        ouster_points = (xyz.unpack_from(ouster.data, row * ouster.row_step + col * ouster.point_step)
                         for row in range(0, ouster.height, 2) for col in range(0, ouster.width, 16))
        assert_wall_in_raw_scan(ouster_points, poses[ouster.header.frame_id], wall_x)
        assert_wall_in_raw_scan(scan_points(hokuyo), poses[hokuyo.header.frame_id], wall_x)
    assert cloud.header.frame_id == 'base_footprint'
    assert cloud.header.stamp.sec or cloud.header.stamp.nanosec
    # Check the wall in base_footprint; the inner face of the café east wall is at x=4.18 m.
    offsets = {field.name: field.offset for field in cloud.fields}
    float_format = '>f' if cloud.is_bigendian else '<f'
    heights = []
    for index in range(cloud.width * cloud.height):
        x, y, z = (struct.unpack_from(float_format, cloud.data, index * cloud.point_step + offsets[axis])[0]
                   for axis in ('x', 'y', 'z'))
        if abs(x - wall_x) < 0.04 and abs(y) < 1.21:
            heights.append(z)
    assert heights and max(heights) - min(heights) > 0.3


@pytest.mark.skipif(os.environ.get('HSKY_ENABLE_MUJOCO') != '1', reason='requires MuJoCo overlay')
def test_custom_spawn_restored_by_reset(tmp_path, monkeypatch):
    """Use native reset (no override) and compare world-referenced GT/TF at matching stamps."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros'))
    monkeypatch.setenv('XDG_CACHE_HOME', str(tmp_path / 'cache'))
    monkeypatch.setenv('CYCLONEDDS_URI', (
        '<CycloneDDS><Domain><General><MaxMessageSize>1400B</MaxMessageSize>'
        '<FragmentSize>1280B</FragmentSize></General>'
        f'<Discovery><Tag>{uuid.uuid4().hex}</Tag>'
        '<ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex>'
        '</Discovery></Domain></CycloneDDS>'))
    namespace = 'spawn_gt'
    rclpy.init()
    node = rclpy.create_node('observer', namespace=namespace)
    raw, canonical, base_tf = (deque(maxlen=400) for _ in range(3))
    for topic, queue in [('simulator/floating_base_state', raw), ('localization/odometry', canonical)]:
        node.create_subscription(Odometry, topic, queue.append, 100)
    node.create_subscription(TFMessage, 'tf', lambda msg: base_tf.extend(
        t for t in msg.transforms if t.header.frame_id == 'odom' and t.child_frame_id == 'base_forward_link'), 100)
    x, y, z, yaw = 2., -1., 0.25, 1.57
    expected_q = (0., 0., math.sin(yaw/2), math.cos(yaw/2))

    def wait_pose(expected_x, expected_y, quaternion, *, after=0, height=None, timeout=5.):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and sim.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.02)
            sources = {stamp_key(m.header.stamp): m for m in raw}
            transforms = {stamp_key(m.header.stamp): m for m in base_tf}
            for msg in reversed(canonical):
                stamp = stamp_key(msg.header.stamp)
                pose = msg.pose.pose
                q = pose.orientation
                dot = sum(a*b for a, b in zip(quaternion, (q.x, q.y, q.z, q.w)))
                if (stamp > after and stamp in sources and stamp in transforms
                        and abs(pose.position.x - expected_x) < 0.06
                        and abs(pose.position.y - expected_y) < 0.06
                        and abs(dot) > math.cos(0.06 / 2)
                        and (height is None or abs(pose.position.z - height) < 0.035)):
                    assert_odom_matches(msg, sources[stamp], transforms[stamp], 'ground_truth')
                    return msg
        pytest.fail(f'No matched GT/TF for spawn/reset x={expected_x}, y={expected_y}, z={height}: '
                    f'{log.read_text()[-4000:]}')

    log = tmp_path / 'launch.log'
    try:
        with log.open('w') as stream:
            sim = subprocess.Popen([
                'ros2', 'launch', 'hsky_mujoco', 'mujoco_united.launch.py',
                f'namespace:={namespace}', 'headless:=true', 'use_rviz:=false', 'use_lidar:=false',
                'odom_mode:=ground_truth', f'x:={x}', f'y:={y}', f'z:={z}', f'yaw:={yaw}',
            ], stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                # DDS may discover the initial sample after the robot has settled;
                # check XY/yaw here and the initial absolute height on the native reset below.
                startup = wait_pose(x, y, expected_q, timeout=40.)
                prefix = f'/{namespace}/mujoco_ros2_control_node'
                call_service(node, SetPause, prefix + '/set_pause', SetPause.Request(paused=True))
                state = FreeJointState(name='base_forward_link')
                state.pose.pose.position.x = -1.
                state.pose.pose.position.z = z
                state.pose.pose.orientation.w = 1.
                request = ResetWorld.Request()
                request.state_overrides.free_joints = [state]
                call_service(node, ResetWorld, prefix + '/reset_world', request)
                call_service(node, SetPause, prefix + '/set_pause', SetPause.Request(paused=False))
                displaced = wait_pose(-1., 0., (0., 0., 0., 1.), after=stamp_key(startup.header.stamp))
                call_service(node, SetPause, prefix + '/set_pause', SetPause.Request(paused=True))
                # The default reset must restore the originally configured pose, not the last override.
                call_service(node, ResetWorld, prefix + '/reset_world', ResetWorld.Request())
                call_service(node, SetPause, prefix + '/set_pause', SetPause.Request(paused=False))
                # Sample during the initial fall; tolerance allows a few physics/control steps.
                wait_pose(x, y, expected_q, after=stamp_key(displaced.header.stamp), height=z)
            finally:
                sim.send_signal(signal.SIGINT)
                try:
                    sim.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(sim.pid, signal.SIGKILL)
                    sim.wait()
                    raise
    finally:
        node.destroy_node()
        rclpy.shutdown()
