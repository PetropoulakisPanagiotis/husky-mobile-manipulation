#!/usr/bin/env python3
"""Husky-specific post-Collision-Monitor safety release limiter.

The node sits *after* nav2_collision_monitor. Safety STOPs and same-direction
command reductions pass immediately. Later command increases are limited from
the Twist this node actually published on the previous sample. Longitudinal
``linear.x`` reversals use a brake-to-zero handoff, while ``angular.z`` may
reverse continuously through zero under the angular acceleration limit so a
normal S-curve does not stop the whole Husky. A final lateral-acceleration bound
reduces linear speed first while preserving yaw authority.

Only the Husky planar DOFs (``linear.x`` and ``angular.z``) are accepted. Missing
or invalid input produces repeated exact zero commands. No odometry is used: the
rate limit is based on the command stream and the node's own last published
command.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import sys
import time
from typing import Optional

from geometry_msgs.msg import Twist
from hsky_common.node_shutdown import run_ros_node, wait_for_final_twist
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener

from safety_release_limiter_core import (
    limit_twist_one_sided,
    validate_watchdog_timing,
)


@dataclass(frozen=True)
class ReleaseLimiterConfig:
    """Validated safety-release limiter parameters."""

    input_topic: str
    output_topic: str
    protective_hold_enabled: bool
    protective_hold_topic: str
    protective_hold_timeout: float
    obstacle_cloud_topic: str
    obstacle_source_timeout: float
    obstacle_base_frame: str
    obstacle_odom_frame: str
    obstacle_base_shift_correction: bool
    input_timeout: float
    watchdog_frequency: float
    max_linear_acceleration: float
    max_angular_acceleration: float
    max_lateral_acceleration: float
    zero_epsilon: float


class SafetyReleaseLimiterNode(Node):
    """Pass safety reductions immediately and bound only command release."""

    _MIN_WATCHDOG_CHECKS_PER_TIMEOUT = 4

    _PARAMETER_DEFAULTS = {
        "input_topic": "navigation_controller/cmd_vel_collision_filtered",
        "output_topic": "navigation_controller/cmd_vel",
        "protective_hold_enabled": False,
        "protective_hold_topic": "navigation/collision_protective_hold",
        "protective_hold_timeout": 1.0,
        "obstacle_cloud_topic": "",
        "obstacle_source_timeout": 0.0,
        "obstacle_base_frame": "",
        "obstacle_odom_frame": "",
        "obstacle_base_shift_correction": False,
        "input_timeout": 0.20,
        "watchdog_frequency": 20.0,
        "zero_epsilon": 1.0e-6,
    }

    # These are intentionally required instead of duplicated here. The launch
    # files inject them from the Adaptive Pure Pursuit controller config so the
    # controller and downstream safety chain have one acceleration-limit source.
    _REQUIRED_PARAMETER_TYPES = {
        "max_linear_acceleration": Parameter.Type.DOUBLE,
        "max_angular_acceleration": Parameter.Type.DOUBLE,
        "max_lateral_acceleration": Parameter.Type.DOUBLE,
    }

    def __init__(self) -> None:
        super().__init__("safety_release_limiter")
        self.config = self._load_config()
        (
            self._resolved_input_topic,
            self._resolved_output_topic,
        ) = self._resolve_and_validate_topics(self.config)

        command_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self._publisher = self.create_publisher(
            Twist, self.config.output_topic, command_qos
        )
        self._subscription = self.create_subscription(
            Twist, self.config.input_topic, self._command_callback, command_qos
        )
        self._protective_hold_subscription = None
        if self.config.protective_hold_enabled:
            hold_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            self._protective_hold_subscription = self.create_subscription(
                Bool,
                self.config.protective_hold_topic,
                self._protective_hold_callback,
                hold_qos,
            )

        now_ns = self._steady_now_ns()
        self._last_input_ns: Optional[int] = None
        self._last_output_ns = now_ns
        self._last_output = self._zero_components()
        # Startup is fail-safe: the first non-zero command is rate-limited from
        # the exact-zero output published below.
        self._limiting_active = False
        self._stale_latched = True
        # True only while the most recently processed input is invalid. A later
        # valid input clears this automatically; it is not a manual-reset latch.
        self._invalid_input_active = False
        # An enabled gate starts held and needs fresh permission from the manager.
        self._protective_hold_active = self.config.protective_hold_enabled
        self._last_protective_hold_ns: Optional[int] = None

        # Full Safety checks the same observation as Collision Monitor. Store
        # only its validated header, not a second copy of a LiDAR frame.
        self._obstacle = None
        self._last_ros_time_ns = 0
        self._last_clock_progress_ns = now_ns
        self._obstacle_block_reason = None
        if self.config.obstacle_cloud_topic:
            self._obstacle_tf = Buffer()
            self._obstacle_tf_listener = TransformListener(self._obstacle_tf, self)
            self._obstacle_subscription = self.create_subscription(
                PointCloud2, self.config.obstacle_cloud_topic,
                self._obstacle_callback, qos_profile_sensor_data,
            )

        self._watchdog_timer = self.create_timer(
            1.0 / self.config.watchdog_frequency,
            self._watchdog_callback,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

        # Start fail-safe. This also initializes downstream command consumers
        # before any Collision Monitor sample has arrived.
        self._publish_zero(now_ns)
        hold_description = (
            f"enabled topic={self.config.protective_hold_topic!r}"
            if self.config.protective_hold_enabled
            else "disabled"
        )
        self.get_logger().info(
            "Continuous one-sided safety limiter active: "
            f"{self._resolved_input_topic} -> {self._resolved_output_topic}; "
            f"a_linear={self.config.max_linear_acceleration:.3f} m/s^2, "
            f"a_angular={self.config.max_angular_acceleration:.3f} rad/s^2, "
            f"a_lateral={self.config.max_lateral_acceleration:.3f} m/s^2, "
            f"input_timeout={self.config.input_timeout:.3f} s, "
            f"watchdog={self.config.watchdog_frequency:.1f} Hz, "
            f"protective_hold={hold_description}; "
            f"obstacle_source={self.config.obstacle_cloud_topic or 'disabled'!r}; "
            "linear.x reversals brake to zero; angular.z reversals slew through zero"
        )

    def _load_config(self) -> ReleaseLimiterConfig:
        values: dict[str, object] = {}
        for name, default in self._PARAMETER_DEFAULTS.items():
            values[name] = self.declare_parameter(
                name, default, ParameterDescriptor(read_only=True)
            ).value
        for name, parameter_type in self._REQUIRED_PARAMETER_TYPES.items():
            values[name] = self.declare_parameter(
                name, parameter_type, ParameterDescriptor(read_only=True)
            ).value
            if values[name] is None:
                raise ValueError(
                    f"{name} must be supplied from the controller motion-limit config"
                )

        config = ReleaseLimiterConfig(
            input_topic=str(values["input_topic"]),
            output_topic=str(values["output_topic"]),
            protective_hold_enabled=bool(values["protective_hold_enabled"]),
            protective_hold_topic=str(values["protective_hold_topic"]),
            protective_hold_timeout=float(values["protective_hold_timeout"]),
            obstacle_cloud_topic=str(values["obstacle_cloud_topic"]),
            obstacle_source_timeout=float(values["obstacle_source_timeout"]),
            obstacle_base_frame=str(values["obstacle_base_frame"]),
            obstacle_odom_frame=str(values["obstacle_odom_frame"]),
            obstacle_base_shift_correction=bool(values["obstacle_base_shift_correction"]),
            input_timeout=float(values["input_timeout"]),
            watchdog_frequency=float(values["watchdog_frequency"]),
            max_linear_acceleration=float(values["max_linear_acceleration"]),
            max_angular_acceleration=float(values["max_angular_acceleration"]),
            max_lateral_acceleration=float(values["max_lateral_acceleration"]),
            zero_epsilon=float(values["zero_epsilon"]),
        )
        self._validate_config(config)
        return config

    @classmethod
    def _validate_config(cls, config: ReleaseLimiterConfig) -> None:
        if not config.input_topic.strip():
            raise ValueError("input_topic must not be empty")
        if not config.output_topic.strip():
            raise ValueError("output_topic must not be empty")
        if config.input_topic.strip() == config.output_topic.strip():
            raise ValueError("input_topic and output_topic must be different")
        if config.protective_hold_enabled and not config.protective_hold_topic.strip():
            raise ValueError(
                "protective_hold_topic must not be empty when protective_hold_enabled=true"
            )

        positive = {
            "input_timeout": config.input_timeout,
            "watchdog_frequency": config.watchdog_frequency,
            "max_linear_acceleration": config.max_linear_acceleration,
            "max_angular_acceleration": config.max_angular_acceleration,
            "max_lateral_acceleration": config.max_lateral_acceleration,
        }
        if config.protective_hold_enabled:
            positive["protective_hold_timeout"] = config.protective_hold_timeout
        if config.obstacle_cloud_topic:
            positive["obstacle_source_timeout"] = config.obstacle_source_timeout
            if not config.obstacle_base_frame or (
                config.obstacle_base_shift_correction and not config.obstacle_odom_frame
            ):
                raise ValueError("Obstacle health checking requires the Collision Monitor TF frames")
        for name, value in positive.items():
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and greater than zero")
        if config.watchdog_frequency > 200.0:
            raise ValueError("watchdog_frequency must not exceed 200 Hz")
        validate_watchdog_timing(
            config.input_timeout,
            config.watchdog_frequency,
            minimum_checks_per_timeout=cls._MIN_WATCHDOG_CHECKS_PER_TIMEOUT,
        )
        if not math.isfinite(config.zero_epsilon) or config.zero_epsilon < 0.0:
            raise ValueError("zero_epsilon must be finite and non-negative")

    def _resolve_and_validate_topics(
        self, config: ReleaseLimiterConfig
    ) -> tuple[str, str]:
        """Resolve ROS names including namespace/remaps and reject self-feedback."""

        # rclpy uses this same resolver when creating publishers/subscriptions.
        # Validate before creating either velocity endpoint so a standalone node
        # fails closed even when two different parameter strings alias after
        # namespace expansion or ROS remapping.
        resolved_input = self.resolve_topic_name(config.input_topic)
        resolved_output = self.resolve_topic_name(config.output_topic)
        if resolved_input == resolved_output:
            raise ValueError(
                "input_topic and output_topic resolve to the same ROS topic; "
                "refusing a self-feedback loop: "
                f"{config.input_topic!r} -> {resolved_input!r}, "
                f"{config.output_topic!r} -> {resolved_output!r}"
            )
        if config.protective_hold_enabled:
            resolved_hold = self.resolve_topic_name(config.protective_hold_topic)
            if resolved_hold in {resolved_input, resolved_output}:
                raise ValueError(
                    "protective_hold_topic must resolve to a topic distinct from "
                    "the Twist input/output topics"
                )
        if config.obstacle_cloud_topic:
            if self.resolve_topic_name(config.obstacle_cloud_topic) in {resolved_input, resolved_output}:
                raise ValueError("obstacle_cloud_topic must be distinct from the Twist input/output")
        return resolved_input, resolved_output

    @staticmethod
    def _steady_now_ns() -> int:
        """Return monotonic time for local limiter/watchdog elapsed-time math."""
        return time.monotonic_ns()

    def _protective_hold_callback(self, message: Bool) -> None:
        """Apply the manager's explicit post-STOP permission gate."""

        now_ns = self._steady_now_ns()
        self._last_protective_hold_ns = now_ns
        requested_hold = bool(message.data)

        if requested_hold:
            if not self._protective_hold_active:
                self.get_logger().warning(
                    "Protective hold ACTIVE: manager blocked post-Collision-Monitor release"
                )
            self._protective_hold_active = True
            self._publish_zero(now_ns)
            return

        if not self._protective_hold_active:
            return

        self.get_logger().info(
            "Protective hold CLEARED by manager; continuous one-sided limiting resumes"
        )
        self._protective_hold_active = False
        # Preserve an exact-zero starting point. The next fresh Collision Monitor
        # command is limited from this actual final output rather than jumping to
        # the old controller command.
        self._publish_zero(now_ns)

    def _observation_clock_ns(self, steady_ns: int) -> int:
        ros_ns = self.get_clock().now().nanoseconds
        if ros_ns < self._last_ros_time_ns:
            self._obstacle = None
        if ros_ns != self._last_ros_time_ns:
            self._last_clock_progress_ns = steady_ns
            self._last_ros_time_ns = ros_ns
        return ros_ns

    def _obstacle_callback(self, message: PointCloud2) -> None:
        steady_ns = self._steady_now_ns()
        self._observation_clock_ns(steady_ns)
        stamp = message.header.stamp
        fields = {
            field.name for field in message.fields
            if field.datatype == PointField.FLOAT32 and field.count == 1
            and field.offset + 4 <= message.point_step
        }
        if (
            not message.header.frame_id
            or stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000
            or (stamp.sec == 0 and stamp.nanosec == 0)
            or not {"x", "y", "z"}.issubset(fields)
            or message.is_bigendian != (sys.byteorder == "big")
            or message.height == 0
            or message.row_step < message.width * message.point_step
            or len(message.data) != message.row_step * message.height
        ):
            self._obstacle = None
            self._publish_zero(steady_ns)
            return

        observation_time = Time.from_msg(stamp)
        if self._obstacle is not None:
            previous_time, previous_frame, _ = self._obstacle
            if observation_time == previous_time and message.header.frame_id == previous_frame:
                # Replaying one stamp cannot keep a stalled source alive.
                return
        self._obstacle = (observation_time, message.header.frame_id, steady_ns)

    def _obstacle_blocks_motion(self, steady_ns: int) -> bool:
        if not self.config.obstacle_cloud_topic:
            return False
        ros_ns = self._observation_clock_ns(steady_ns)
        timeout_ns = int(self.config.obstacle_source_timeout * 1e9)
        if ros_ns == 0 or steady_ns - self._last_clock_progress_ns > timeout_ns:
            reason = "ROS clock is missing or stalled"
        elif self._obstacle is None:
            reason = "no valid obstacle cloud received"
        else:
            stamp, frame, arrival_ns = self._obstacle
            age_ns = ros_ns - stamp.nanoseconds
            if age_ns < 0 or age_ns > timeout_ns or steady_ns - arrival_ns > timeout_ns:
                reason = "obstacle cloud is stale or has a future stamp"
            else:
                base = self.config.obstacle_base_frame
                if self.config.obstacle_base_shift_correction:
                    transform_ready = self._obstacle_tf.can_transform_full(
                        base, Time(), frame, stamp, self.config.obstacle_odom_frame
                    )
                else:
                    transform_ready = self._obstacle_tf.can_transform(base, frame, stamp)
                reason = None if transform_ready else "obstacle frame cannot be transformed to the base"
        if reason != self._obstacle_block_reason:
            if reason:
                self.get_logger().warning(f"Full Safety is holding zero: {reason}")
            else:
                self.get_logger().info("Obstacle observation is usable; bounded velocity release allowed")
            self._obstacle_block_reason = reason
        return reason is not None

    @staticmethod
    def _zero_components() -> tuple[float, float, float, float, float, float]:
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    @staticmethod
    def _components(message: Twist) -> tuple[float, float, float, float, float, float]:
        return (
            float(message.linear.x),
            float(message.linear.y),
            float(message.linear.z),
            float(message.angular.x),
            float(message.angular.y),
            float(message.angular.z),
        )

    @staticmethod
    def _twist_from_components(
        components: tuple[float, float, float, float, float, float]
    ) -> Twist:
        message = Twist()
        (
            message.linear.x,
            message.linear.y,
            message.linear.z,
            message.angular.x,
            message.angular.y,
            message.angular.z,
        ) = components
        return message

    def _hold_blocks_release(self, now_ns: int) -> bool:
        if not self.config.protective_hold_enabled:
            return False
        last_hold_ns = self._last_protective_hold_ns
        if last_hold_ns is None or (now_ns - last_hold_ns) * 1.0e-9 > self.config.protective_hold_timeout:
            if not self._protective_hold_active:
                self.get_logger().warning("Protective HOLD permission stale; commanding exact zero")
                self._protective_hold_active = True
        return self._protective_hold_active

    def _command_callback(self, message: Twist) -> None:
        now_ns = self._steady_now_ns()
        requested = self._components(message)

        if not all(math.isfinite(value) for value in requested):
            self._last_input_ns = now_ns
            self._publish_zero(now_ns)
            if not self._invalid_input_active:
                self.get_logger().error(
                    "Received non-finite Collision Monitor Twist; commanding exact zero"
                )
            self._invalid_input_active = True
            self._stale_latched = False
            return

        # If the previous input stream was already stale but the watchdog did
        # not get CPU time to run, force a zero sample before accepting release.
        if self._last_input_ns is not None:
            gap = (now_ns - self._last_input_ns) * 1.0e-9
            if gap > self.config.input_timeout:
                self._publish_zero(now_ns)

        self._last_input_ns = now_ns
        self._stale_latched = False

        obstacle_blocks_motion = self._obstacle_blocks_motion(now_ns)
        if self._hold_blocks_release(now_ns) or obstacle_blocks_motion:
            self._publish_zero(now_ns)
            return

        dt = max(0.0, (now_ns - self._last_output_ns) * 1.0e-9)
        try:
            output, request_reached = limit_twist_one_sided(
                self._last_output,
                requested,
                self.config.max_linear_acceleration,
                self.config.max_angular_acceleration,
                dt,
                max_lateral_acceleration=self.config.max_lateral_acceleration,
                zero_epsilon=self.config.zero_epsilon,
            )
        except ValueError as exception:
            self._publish_zero(now_ns)
            if not self._invalid_input_active:
                self.get_logger().error(
                    "Rejected invalid/non-planar Collision Monitor Twist; "
                    f"commanding exact zero: {exception}"
                )
            self._invalid_input_active = True
            return

        self._invalid_input_active = False
        limiting_now = not request_reached
        if limiting_now and not self._limiting_active:
            self.get_logger().debug(
                "Husky release limiter ACTIVE: bounding command release from "
                "the actual final output"
            )
        elif self._limiting_active and not limiting_now:
            self.get_logger().debug(
                "Husky release limiter no longer constraining this sample"
            )
        self._limiting_active = limiting_now
        self._publish_components(output, now_ns)

    def _watchdog_callback(self) -> None:
        now_ns = self._steady_now_ns()
        obstacle_blocks_motion = self._obstacle_blocks_motion(now_ns)
        protective_hold = self._hold_blocks_release(now_ns)
        stale = self._last_input_ns is None
        age_seconds = math.inf
        if self._last_input_ns is not None:
            age_seconds = (now_ns - self._last_input_ns) * 1.0e-9
            stale = age_seconds > self.config.input_timeout

        if stale or protective_hold or obstacle_blocks_motion:
            self._publish_zero(now_ns)
        if not stale:
            return

        if not self._stale_latched:
            age_text = "no command received" if math.isinf(age_seconds) else f"age={age_seconds:.3f}s"
            self.get_logger().warning(
                "Collision Monitor command input stale; commanding exact zero "
                f"({age_text})"
            )
        self._stale_latched = True

    def _publish_components(
        self,
        components: tuple[float, float, float, float, float, float],
        now_ns: int,
    ) -> None:
        self._publisher.publish(self._twist_from_components(components))
        self._last_output = components
        self._last_output_ns = now_ns

    def _publish_zero(self, now_ns: Optional[int] = None) -> None:
        if now_ns is None:
            now_ns = self._steady_now_ns()
        self._publish_components(self._zero_components(), now_ns)

    def publish_final_stop(self) -> None:
        """Send and acknowledge exact zero before destroying the publisher."""
        self._publish_zero()
        wait_for_final_twist(self, self._publisher)


def main(args: Optional[list[str]] = None) -> None:
    run_ros_node(SafetyReleaseLimiterNode, args, before_shutdown=SafetyReleaseLimiterNode.publish_final_stop)


if __name__ == "__main__":
    main()
