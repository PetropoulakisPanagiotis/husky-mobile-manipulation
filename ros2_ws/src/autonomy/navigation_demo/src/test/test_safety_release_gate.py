"""Exercise the release gate through the public Safety launch and real ROS topics."""

from contextlib import contextmanager
import os
from pathlib import Path
import signal
import struct
import subprocess
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool
from tf2_ros import StaticTransformBroadcaster


def test_safety_release_gate(monkeypatch, tmp_path):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(180 + os.getpid() % 35))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "logs"))
    namespace = "safety_release_test"
    log_path = Path(tmp_path) / "launch.log"

    rclpy.init()
    fixture = rclpy.create_node("fixture", namespace=namespace)
    try:
        commands = fixture.create_publisher(Twist, "navigation_controller/cmd_vel_raw", 10)
        hold = fixture.create_publisher(
            Bool, "test/hold", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        speed = []
        fixture.create_subscription(
            Twist, "navigation_controller/cmd_vel", lambda message: speed.append(message.linear.x), 10
        )
        commanded = Twist()
        commanded.linear.x = 0.2

        def drive_for(seconds, hold_state=None):
            speed.clear()
            stop_at = time.monotonic() + seconds
            while time.monotonic() < stop_at:
                if hold_state is not None:
                    hold.publish(Bool(data=hold_state))
                commands.publish(commanded)
                rclpy.spin_once(fixture, timeout_sec=0.02)
                time.sleep(0.01)
            assert speed
            return list(speed)

        with running_ros([
            "ros2", "launch", "navigation_demo", "collision_monitor.launch.py",
            f"namespace:={namespace}", "safety_mode:=limiter", "use_sim_time:=true",
            "protective_hold_topic:=test/hold", "protective_hold_timeout:=0.3",
        ], log_path) as launch:
            deadline = time.monotonic() + 10
            while launch.poll() is None and time.monotonic() < deadline:
                if (fixture.count_publishers("navigation_controller/cmd_vel")
                        and fixture.count_subscribers("navigation_controller/cmd_vel_raw")
                        and fixture.count_subscribers("test/hold")):
                    break
                rclpy.spin_once(fixture, timeout_sec=0.05)
            else:
                raise AssertionError(log_path.read_text())

            assert_read_only(fixture, "safety_release_limiter", "protective_hold_enabled", True, False)

            # The permission source is absent at startup.
            assert set(drive_for(0.45)) == {0.0}
            assert max(drive_for(1.2, False)) > 0.005

            # Permission stops while fresh Twist requests continue.
            drive_for(0.6)
            assert set(drive_for(0.45)) == {0.0}

            assert max(drive_for(1.2, False)) > 0.005
            assert set(drive_for(0.45, True)[-5:]) == {0.0}

    finally:
        fixture.destroy_node()
        rclpy.shutdown()


def assert_read_only(fixture, node_name, name, original, modified):
    set_values = fixture.create_client(SetParameters, f"{node_name}/set_parameters")
    assert set_values.wait_for_service(timeout_sec=4)
    request = SetParameters.Request(parameters=[Parameter(name, value=modified).to_parameter_msg()])
    response = set_values.call_async(request)
    rclpy.spin_until_future_complete(fixture, response, timeout_sec=3)
    assert not response.result().results[0].successful
    get_values = fixture.create_client(GetParameters, f"{node_name}/get_parameters")
    assert get_values.wait_for_service(timeout_sec=4)
    response = get_values.call_async(GetParameters.Request(names=[name]))
    rclpy.spin_until_future_complete(fixture, response, timeout_sec=3)
    assert response.result().values[0].bool_value == original


@contextmanager
def running_ros(command, log_path):
    with log_path.open("w") as log:
        process = subprocess.Popen(
            command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
        )
        try:
            yield process
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=3)


def test_full_safety_requires_usable_observation(monkeypatch, tmp_path):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(180 + os.getpid() % 35))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "logs-full"))
    namespace = "full_observation_test"
    rclpy.init()
    fixture = rclpy.create_node("fixture", namespace=namespace)
    try:
        clock = fixture.create_publisher(Clock, "/clock", qos_profile_sensor_data)
        obstacles = fixture.create_publisher(PointCloud2, "test/obstacles", qos_profile_sensor_data)
        twists = fixture.create_publisher(Twist, "navigation_controller/cmd_vel_raw", 10)
        speeds = []
        fixture.create_subscription(
            Twist, "navigation_controller/cmd_vel", lambda message: speeds.append(message.linear.x), 10
        )
        robot_tf = StaticTransformBroadcaster(fixture)
        requested = Twist()
        requested.linear.x = 0.1
        sim_ns = 2_000_000_000
        last_stamp = sim_ns

        def drive_for(seconds, *, advance=True, cloud=None, use_clock=True):
            nonlocal sim_ns, last_stamp
            speeds.clear()
            stop_at = time.monotonic() + seconds
            while time.monotonic() < stop_at:
                if advance:
                    sim_ns += 40_000_000
                if use_clock:
                    clock.publish(Clock(clock=Time(nanoseconds=sim_ns).to_msg()))
                if cloud:
                    if cloud != "replay":
                        last_stamp = sim_ns + {
                            "stale": -1_000_000_000,
                            "future": 1_000_000_000,
                        }.get(cloud, -40_000_000)
                    message = PointCloud2()
                    message.header.frame_id = "missing_frame" if cloud == "missing_tf" else "base_footprint"
                    message.header.stamp = Time(nanoseconds=last_stamp).to_msg()
                    message.fields = [
                        PointField(name=axis, offset=index * 4, datatype=PointField.FLOAT32, count=1)
                        for index, axis in enumerate("xyz")
                    ]
                    message.point_step = 12
                    message.height = 1
                    if cloud == "near_obstacle":
                        message.width = 1
                        message.row_step = 12
                        message.data = struct.pack("<3f", 0.52, 0.0, 0.2)
                    obstacles.publish(message)
                twists.publish(requested)
                rclpy.spin_once(fixture, timeout_sec=0.03)
                time.sleep(0.015)
            assert speeds
            return list(speeds)

        log_path = tmp_path / "full.log"
        with running_ros([
            "ros2", "launch", "navigation_demo", "collision_monitor.launch.py",
            f"namespace:={namespace}", "use_namespaced_tf:=false", "safety_mode:=full",
            "use_sim_time:=true", "pointcloud_topic:=test/obstacles",
        ], log_path) as launch:
            deadline = time.monotonic() + 12
            while launch.poll() is None and time.monotonic() < deadline:
                if (
                    fixture.count_publishers("navigation_controller/cmd_vel")
                    and fixture.count_subscribers("navigation_controller/cmd_vel_raw")
                    and obstacles.get_subscription_count() == 2
                ):
                    break
                rclpy.spin_once(fixture, timeout_sec=0.05)
            else:
                raise AssertionError(log_path.read_text())

            assert set(drive_for(0.6, advance=False, use_clock=False)) == {0.0}
            assert set(drive_for(0.6)) == {0.0}
            assert set(drive_for(0.6, cloud="empty")) == {0.0}

            transform = TransformStamped()
            transform.header.frame_id = "odom"
            transform.child_frame_id = "base_footprint"
            transform.transform.rotation.w = 1.0
            robot_tf.sendTransform(transform)
            assert max(drive_for(1.4, cloud="empty")) > 0.005

            assert set(drive_for(0.65, cloud="near_obstacle")[-5:]) == {0.0}
            assert set(drive_for(0.65, cloud="stale")[-5:]) == {0.0}
            assert set(drive_for(0.65, cloud="future")[-5:]) == {0.0}
            assert set(drive_for(0.65, cloud="missing_tf")[-5:]) == {0.0}
            assert max(drive_for(1.1, cloud="empty")) > 0.005
            assert set(drive_for(0.9)[-5:]) == {0.0}
            assert max(drive_for(1.1, cloud="empty")) > 0.005
            assert set(drive_for(0.9, advance=False, cloud="replay")[-5:]) == {0.0}
            assert max(drive_for(1.1, cloud="empty")) > 0.005
    finally:
        fixture.destroy_node()
        rclpy.shutdown()


def test_grid_policy_is_read_only_and_startup_override_works(monkeypatch, tmp_path):
    monkeypatch.setenv("ROS_DOMAIN_ID", str(180 + os.getpid() % 35))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "logs-grid"))
    rclpy.init()
    fixture = rclpy.create_node("fixture", namespace="grid_readonly")
    try:
        raw = fixture.create_publisher(OccupancyGrid, "raw", 1)
        outputs = []
        fixture.create_subscription(OccupancyGrid, "processed", lambda m: outputs.append(list(m.data)), 1)
        sample = OccupancyGrid()
        sample.header.frame_id = "map"
        sample.info.resolution = 1.0
        sample.info.width = 2
        sample.info.height = 1
        sample.data = [-1, 100]

        for unknown_is_obstacle, expected in ((False, [0, 100]), (True, [100, 100])):
            log_path = tmp_path / f"grid-{unknown_is_obstacle}.log"
            with running_ros([
                "ros2", "run", "navigation_demo", "conservative_occupancy_grid",
                "--ros-args", "-r", "__ns:=/grid_readonly",
                "-p", "input_topic:=raw", "-p", "output_topic:=processed",
                "-p", f"unknown_is_obstacle:={str(unknown_is_obstacle).lower()}",
            ], log_path):
                assert_read_only(
                    fixture, "conservative_occupancy_grid", "unknown_is_obstacle",
                    unknown_is_obstacle, not unknown_is_obstacle,
                )
                outputs.clear()
                deadline = time.monotonic() + 4
                while time.monotonic() < deadline and not outputs:
                    raw.publish(sample)
                    rclpy.spin_once(fixture, timeout_sec=0.05)
                assert outputs and all(output == expected for output in outputs), log_path.read_text()
            deadline = time.monotonic() + 3
            while fixture.count_publishers("processed") and time.monotonic() < deadline:
                rclpy.spin_once(fixture, timeout_sec=0.05)
    finally:
        fixture.destroy_node()
        rclpy.shutdown()
