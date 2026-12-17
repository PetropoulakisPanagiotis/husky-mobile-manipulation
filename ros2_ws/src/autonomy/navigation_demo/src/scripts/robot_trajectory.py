#!/usr/bin/env python3
"""Track the robot's actual map-frame trajectory for RViz diagnostics."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import time
from typing import Deque, Optional

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from rclpy.duration import Duration
from hsky_common.node_shutdown import run_ros_node
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from navigation_demo.msg import GlobalPlan


@dataclass(frozen=True)
class StoredPose:
    """One accepted trajectory sample."""

    stamp_ns: int
    pose: PoseStamped
    x: float
    y: float
    yaw: float


class RobotTrajectoryTracker(Node):
    """Publish full and recent robot trajectories in one global frame."""

    def __init__(self) -> None:
        super().__init__("robot_trajectory_tracker")

        self.global_frame = self._declare_nonempty_string("global_frame", "map")
        self.robot_frame = self._declare_nonempty_string("robot_frame", "base_footprint")
        self.full_topic = self._declare_nonempty_string("full_topic", "robot_trajectory")
        self.recent_topic = self._declare_nonempty_string(
            "recent_topic", "robot_trajectory_recent"
        )
        self.global_plan_topic = self._declare_nonempty_string(
            "global_plan_topic", "navigation/global_plan"
        )

        self.sample_rate_hz = self._declare_positive_float("sample_rate_hz", 10.0)
        self.full_publish_rate_hz = self._declare_positive_float(
            "full_publish_rate_hz", 1.0
        )
        self.recent_publish_rate_hz = self._declare_positive_float(
            "recent_publish_rate_hz", 10.0
        )
        self.recent_window_sec = self._declare_positive_float(
            "recent_window_sec", 5.0
        )
        self.min_translation = self._declare_nonnegative_float(
            "min_translation", 0.02
        )
        self.min_yaw_change = self._declare_nonnegative_float(
            "min_yaw_change", 0.02
        )
        self.max_tf_age = self._declare_positive_float("max_tf_age", 0.30)
        self.max_future_tf_sec = self._declare_nonnegative_float(
            "max_future_tf_sec", 0.05
        )

        self.reset_on_new_session = self._declare_bool(
            "reset_on_new_session", True
        )
        self.max_full_poses = self._declare_nonnegative_int(
            "max_full_poses", 50000
        )

        if self.min_translation == 0.0 and self.min_yaw_change == 0.0:
            self.get_logger().warning(
                "min_translation and min_yaw_change are both zero; every valid TF "
                "sample will be stored"
            )

        path_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._full_publisher = self.create_publisher(Path, self.full_topic, path_qos)
        self._recent_publisher = self.create_publisher(
            Path, self.recent_topic, path_qos
        )

        self._global_plan_subscription = None
        if self.reset_on_new_session:
            self._global_plan_subscription = self.create_subscription(
                GlobalPlan,
                self.global_plan_topic,
                self._global_plan_callback,
                path_qos,
            )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._full: Deque[StoredPose] = deque()
        self._recent: Deque[StoredPose] = deque()
        self._last_sample: Optional[StoredPose] = None
        self._latest_pose: Optional[StoredPose] = None
        self._active_session_id: Optional[int] = None
        self._warn_times_ns: dict[str, int] = {}

        self._sample_timer = self.create_timer(
            1.0 / self.sample_rate_hz,
            self._sample_once,
        )
        self._full_publish_timer = self.create_timer(
            1.0 / self.full_publish_rate_hz,
            self._publish_full,
        )
        self._recent_publish_timer = self.create_timer(
            1.0 / self.recent_publish_rate_hz,
            self._publish_recent,
        )

        self.get_logger().info(
            "Robot trajectory tracker ready: %s -> %s, full='%s', recent='%s', "
            "sample=%.1f Hz, recent_window=%.1f s"
            % (
                self.global_frame,
                self.robot_frame,
                self.full_topic,
                self.recent_topic,
                self.sample_rate_hz,
                self.recent_window_sec,
            )
        )

    def _declare_nonempty_string(self, name: str, default: str) -> str:
        self.declare_parameter(name, default)
        value = str(self.get_parameter(name).value).strip()
        if not value:
            raise ValueError(f"{name} must not be empty")
        return value

    def _declare_positive_float(self, name: str, default: float) -> float:
        self.declare_parameter(name, default)
        raw = self.get_parameter(name).value
        if isinstance(raw, bool):
            raise ValueError(f"{name} must be numeric, not boolean")
        value = float(raw)
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f"{name} must be finite and > 0")
        return value

    def _declare_nonnegative_float(self, name: str, default: float) -> float:
        self.declare_parameter(name, default)
        raw = self.get_parameter(name).value
        if isinstance(raw, bool):
            raise ValueError(f"{name} must be numeric, not boolean")
        value = float(raw)
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(f"{name} must be finite and >= 0")
        return value

    def _declare_nonnegative_int(self, name: str, default: int) -> int:
        self.declare_parameter(name, default)
        raw = self.get_parameter(name).value
        if isinstance(raw, bool) or not isinstance(raw, int):
            raise ValueError(f"{name} must be an integer")
        if raw < 0:
            raise ValueError(f"{name} must be >= 0")
        return raw

    def _declare_bool(self, name: str, default: bool) -> bool:
        self.declare_parameter(name, default)
        raw = self.get_parameter(name).value
        if not isinstance(raw, bool):
            raise ValueError(f"{name} must be boolean")
        return raw

    @staticmethod
    def _yaw_from_transform(transform: TransformStamped) -> float:
        q = transform.transform.rotation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _angle_difference(a: float, b: float) -> float:
        return math.atan2(math.sin(a - b), math.cos(a - b))

    @staticmethod
    def _stamp_to_ns(stamp) -> int:
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)

    def _warn_throttled(self, key: str, message: str, period_sec: float = 2.0) -> None:
        now_ns = time.monotonic_ns()
        last_ns = self._warn_times_ns.get(key)
        if last_ns is None or now_ns - last_ns >= int(period_sec * 1.0e9):
            self._warn_times_ns[key] = now_ns
            self.get_logger().warning(message)

    def _global_plan_callback(self, message: GlobalPlan) -> None:
        session_id = int(message.session_id)
        if self._active_session_id is None:
            self._active_session_id = session_id
            self._reset_trajectory("first mission session", publish_empty=True)
            return

        if session_id != self._active_session_id:
            old_session = self._active_session_id
            self._active_session_id = session_id
            self._reset_trajectory(
                f"mission session changed {old_session} -> {session_id}",
                publish_empty=True,
            )

    def _reset_trajectory(self, reason: str, publish_empty: bool) -> None:
        self._full.clear()
        self._recent.clear()
        self._last_sample = None
        self._latest_pose = None
        self.get_logger().info(f"Trajectory reset: {reason}")
        if publish_empty:
            self._publish_full()
            self._publish_recent()

    def _lookup_fresh_pose(self) -> Optional[StoredPose]:
        try:
            transform = self._tf_buffer.lookup_transform(
                self.global_frame,
                self.robot_frame,
                Time(),
                timeout=Duration(seconds=0.0),
            )
        except TransformException as exception:
            self._warn_throttled(
                "tf_unavailable",
                "Trajectory TF unavailable %s -> %s: %s"
                % (self.global_frame, self.robot_frame, exception),
            )
            return None

        stamp_ns = self._stamp_to_ns(transform.header.stamp)
        now_ns = self.get_clock().now().nanoseconds
        age_sec = (now_ns - stamp_ns) * 1.0e-9

        if not math.isfinite(age_sec):
            self._warn_throttled("tf_age_invalid", "Trajectory TF age is non-finite")
            return None
        if age_sec > self.max_tf_age:
            self._warn_throttled(
                "tf_stale",
                "Trajectory TF is stale: age=%.3f s, limit=%.3f s"
                % (age_sec, self.max_tf_age),
            )
            return None
        if age_sec < -self.max_future_tf_sec:
            self._warn_throttled(
                "tf_future",
                "Trajectory TF is too far in the future: age=%.3f s" % age_sec,
            )
            return None

        translation = transform.transform.translation
        yaw = self._yaw_from_transform(transform)
        values = (translation.x, translation.y, translation.z, yaw)
        if not all(math.isfinite(value) for value in values):
            self._warn_throttled(
                "tf_nonfinite", "Trajectory TF contains a non-finite pose"
            )
            return None

        pose = PoseStamped()
        pose.header.frame_id = self.global_frame
        pose.header.stamp = transform.header.stamp
        pose.pose.position.x = float(translation.x)
        pose.pose.position.y = float(translation.y)
        pose.pose.position.z = float(translation.z)
        pose.pose.orientation.x = float(transform.transform.rotation.x)
        pose.pose.orientation.y = float(transform.transform.rotation.y)
        pose.pose.orientation.z = float(transform.transform.rotation.z)
        pose.pose.orientation.w = float(transform.transform.rotation.w)

        return StoredPose(
            stamp_ns=stamp_ns,
            pose=pose,
            x=float(translation.x),
            y=float(translation.y),
            yaw=yaw,
        )

    def _sample_once(self) -> None:
        sample = self._lookup_fresh_pose()
        if sample is None:
            return

        self._latest_pose = sample
        self._prune_recent(self.get_clock().now().nanoseconds)

        if self._last_sample is not None:
            translation = math.hypot(
                sample.x - self._last_sample.x,
                sample.y - self._last_sample.y,
            )
            yaw_change = abs(
                self._angle_difference(sample.yaw, self._last_sample.yaw)
            )
            if (
                translation < self.min_translation
                and yaw_change < self.min_yaw_change
            ):
                return

        self._full.append(sample)
        self._recent.append(sample)
        self._last_sample = sample

        if self.max_full_poses > 0:
            while len(self._full) > self.max_full_poses:
                self._full.popleft()

    def _prune_recent(self, now_ns: int) -> None:
        cutoff_ns = now_ns - int(self.recent_window_sec * 1.0e9)
        while self._recent and self._recent[0].stamp_ns < cutoff_ns:
            self._recent.popleft()

    def _path_from_samples(self, samples: Deque[StoredPose]) -> Path:
        message = Path()
        message.header.frame_id = self.global_frame
        message.header.stamp = self.get_clock().now().to_msg()
        message.poses = [sample.pose for sample in samples]
        return message

    def _publish_full(self) -> None:
        self._full_publisher.publish(self._path_from_samples(self._full))

    def _publish_recent(self) -> None:
        now_ns = self.get_clock().now().nanoseconds
        self._prune_recent(now_ns)
        self._recent_publisher.publish(self._path_from_samples(self._recent))


def main(args: Optional[list[str]] = None) -> None:
    run_ros_node(RobotTrajectoryTracker, args)


if __name__ == "__main__":
    main()
