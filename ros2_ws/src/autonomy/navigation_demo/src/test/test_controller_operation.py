"""Exercise the controller's operator interface in an isolated ROS graph."""

from pathlib import Path
import signal
import subprocess
import sys
from time import monotonic
from uuid import uuid4

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("navigation_demo.msg")

from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from navigation_demo.msg import GlobalPlan
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster


PACKAGE = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize(
    ("executable", "config", "node_class"),
    [
        ("adaptive_pure_pursuit.py", "adaptive_pure_pursuit_safe.yaml", "AdaptivePurePursuitNode"),
        ("nonlinear_pose_tracker.py", "nonlinear_pose_tracker.yaml", "NonlinearPoseTrackerNode"),
    ],
)
@pytest.mark.parametrize("shutdown", [signal.SIGINT, signal.SIGTERM, "exception"])
def test_start_track_and_stop(executable, config, node_class, shutdown, monkeypatch, tmp_path):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "219")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path))
    namespace = "controller_test_" + uuid4().hex

    rclpy.init()
    site = rclpy.create_node(
        "operator", namespace=namespace, cli_args=["--ros-args", "-r", "/tf:=tf"],
    )
    entry = PACKAGE / "scripts" / executable
    if shutdown == "exception":
        # Inject an executor callback fault after the first real forward Twist.
        entry = tmp_path / "controller_with_fault.py"
        entry.write_text(f"""
import sys
sys.path.insert(0, {str(PACKAGE / 'scripts')!r})
from {Path(executable).stem} import {node_class}
from adaptive_pure_pursuit import main
from std_srvs.srv import Trigger

class ControllerWithFault({node_class}):
    def __init__(self):
        super().__init__()
        self.create_service(Trigger, 'test/inject_controller_fault', self.inject_fault)

    def inject_fault(self, request, response):
        raise RuntimeError('Injected controller callback failure')

main(node_class=ControllerWithFault)
""")
    controller_log = tmp_path / "controller.log"
    with controller_log.open("w") as log:
        controller = subprocess.Popen(
            [
                sys.executable,
                str(entry),
                "--ros-args", "--params-file", str(PACKAGE / "config" / config),
                "-r", "__ns:=/" + namespace, "-r", "/tf:=tf", "-r", "/tf_static:=tf_static",
                "-p", "rotation_footprint_front:=0.6", "-p", "rotation_footprint_rear:=0.6",
                "-p", "rotation_footprint_half_width:=0.4", "-p", "max_forward_velocity:=0.25",
                "-p", "desired_linear_velocity:=0.25",
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
        )

        def spin_until(predicate, timeout=5.0):
            deadline = monotonic() + timeout
            while not predicate():
                assert controller.poll() is None, controller_log.read_text()
                assert monotonic() < deadline, controller_log.read_text()
                rclpy.spin_once(site, timeout_sec=0.02)

        try:
            plan_publisher = site.create_publisher(
                GlobalPlan, "navigation/global_plan",
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
            odom_publisher = site.create_publisher(Odometry, "localization/odometry", 10)
            transforms = TransformBroadcaster(site)
            commands = []
            site.create_subscription(
                Twist, "navigation_controller/cmd_vel",
                lambda message: commands.append((message.linear.x, message.angular.z)), 10,
            )

            start = site.create_client(Trigger, "navigation_controller/start")
            set_params = site.create_client(SetParameters, "navigation_controller/set_parameters")
            get_params = site.create_client(GetParameters, "navigation_controller/get_parameters")
            spin_until(lambda: all(
                client.service_is_ready() for client in (start, set_params, get_params)
            ))

            # Startup overrides are effective, and a write cannot change a cached value.
            changed = set_params.call_async(SetParameters.Request(parameters=[
                Parameter(name="max_forward_velocity", value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE, double_value=0.023,
                )),
                Parameter(name="start_service", value=ParameterValue(
                    type=ParameterType.PARAMETER_STRING, string_value="changed",
                )),
            ]))
            spin_until(changed.done)
            assert len(changed.result().results) == 2
            assert all(not result.successful for result in changed.result().results)
            readback = get_params.call_async(GetParameters.Request(names=[
                "max_forward_velocity", "start_service",
            ]))
            spin_until(readback.done)
            velocity, service_name = readback.result().values
            assert velocity.double_value == pytest.approx(0.25)
            assert service_name.string_value == "navigation_controller/start"

            # Publish a two-pose plan and continuous odometry. TF first stays
            # absent, then becomes available with an out-of-date timestamp.
            spin_until(lambda: plan_publisher.get_subscription_count() == 1)
            plan = GlobalPlan(session_id=1, plan_id=1)
            plan.path.header.frame_id = "map"
            plan.path.header.stamp = site.get_clock().now().to_msg()
            for x in (0.0, 2.0):
                waypoint = PoseStamped()
                waypoint.header.frame_id = "map"
                waypoint.pose.position.x = x
                waypoint.pose.orientation.w = 1.0
                plan.path.poses.append(waypoint)
            plan_publisher.publish(plan)

            tf_age = None

            def publish_robot_state():
                now = site.get_clock().now()
                odom = Odometry()
                odom.header.stamp = now.to_msg()
                odom_publisher.publish(odom)
                if tf_age is not None:
                    transform = TransformStamped()
                    transform.header.frame_id = "map"
                    transform.child_frame_id = "base_footprint"
                    transform.header.stamp = (now - Duration(seconds=tf_age)).to_msg()
                    transform.transform.rotation.w = 1.0
                    transforms.sendTransform(transform)

            site.create_timer(0.02, publish_robot_state)

            def request_start():
                request = start.call_async(Trigger.Request())
                spin_until(request.done)
                return request.result()

            # Allow the plan and odometry to reach the controller before Start.
            observed_until = monotonic() + 0.4
            spin_until(lambda: monotonic() >= observed_until)
            missing = request_start()
            assert not missing.success
            assert "base_footprint to map" in missing.message
            tf_age = 2.0
            observed_until = monotonic() + 0.4
            spin_until(lambda: monotonic() >= observed_until)
            stale = request_start()
            assert not stale.success
            assert "fresh robot pose" in stale.message
            assert all(command == (0.0, 0.0) for command in commands)

            # Once TF is fresh, the same plan starts and produces a forward Twist.
            tf_age = 0.0
            observed_until = monotonic() + 0.4
            spin_until(lambda: monotonic() >= observed_until)
            assert request_start().success
            spin_until(lambda: commands and commands[-1][0] > 0.0)

            # Odometry and TF stay healthy through shutdown so the observed
            # zero after the forward command is due to the final stop.
            if shutdown == "exception":
                fault = site.create_client(Trigger, "test/inject_controller_fault")
                spin_until(fault.service_is_ready)
                fault.call_async(Trigger.Request())
            else:
                controller.send_signal(shutdown)
            deadline = monotonic() + 3.0
            while controller.poll() is None or commands[-1] != (0.0, 0.0):
                assert monotonic() < deadline, "did not receive the final zero Twist"
                rclpy.spin_once(site, timeout_sec=0.02)
            if shutdown == "exception":
                assert controller.returncode != 0
                assert "Injected controller callback failure" in controller_log.read_text()
            else:
                assert controller.returncode == 0
        finally:
            if controller.poll() is None:
                controller.kill()
                controller.wait(timeout=3.0)
            site.destroy_node()
            rclpy.try_shutdown()


def test_start_and_stop_reject_same_resolved_service(monkeypatch):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "219")
    namespace = "controller_test_" + uuid4().hex
    result = subprocess.run(
        [
            sys.executable, str(PACKAGE / "scripts/adaptive_pure_pursuit.py"), "--ros-args",
            "-r", f"__ns:=/{namespace}",
            "-p", "start_service:=test/command",
            "-p", f"stop_service:=/{namespace}/test/command",
            "-p", "rotation_footprint_front:=0.6",
            "-p", "rotation_footprint_rear:=0.6",
            "-p", "rotation_footprint_half_width:=0.4",
        ],
        text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=8, check=False,
    )
    assert result.returncode != 0
    assert "Start and Stop must use distinct services" in result.stdout
