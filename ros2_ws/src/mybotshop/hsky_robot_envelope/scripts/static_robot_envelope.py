#!/usr/bin/env python3
"""Publish nominal and padded robot envelopes for ROS 2 Humble.

Visualization:
- nominal 3D AABB: green
- padded/margin 3D AABB: red
- nominal 2D XY footprint
- padded/margin 2D XY footprint (self-filter)
- separate planning 2D XY footprint

The launch file computes the padded bounds from the shared YAML.

X/Y margins are symmetric:
    padded_min = nominal_min - margin
    padded_max = nominal_max + margin

Z is intentionally asymmetric:
    padded_zmin = nominal_zmin
    padded_zmax = nominal_zmax + z_margin

Hokuyo uses these same bounds. A negative Z offset lowers the top face.
Post-fusion uses the nominal box. Ouster uses the URDF.
"""

from __future__ import annotations

import math
import signal
from typing import Optional, Tuple

from geometry_msgs.msg import Point32, PolygonStamped
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from visualization_msgs.msg import Marker


BoundsTuple = Tuple[float, float, float, float, float, float]


class StaticRobotEnvelope(Node):
    """Publish nominal and padded AABBs and their XY projections."""

    def __init__(self) -> None:
        super().__init__("static_robot_envelope")

        axes = ("xmin", "xmax", "ymin", "ymax", "zmin", "zmax")
        defaults = {
            "frame_id": "base_footprint",
            "nominal_box_topic": "robot_envelope/bounding_box_nominal",
            "margin_box_topic": "robot_envelope/bounding_box_margin",
            "nominal_footprint_topic": "robot_envelope/footprint_nominal",
            "margin_footprint_topic": "robot_envelope/footprint_margin",
            "planning_footprint_topic": "robot_envelope/footprint_planning",
            **{f"planning_{axis}": 0.0 for axis in axes[:4]},
            **{f"nominal_{axis}": 0.0 for axis in axes},
            **{f"margin_{axis}": 0.0 for axis in axes},
            "footprint_z": 0.0,
            "publish_rate_hz": 2.0,
            "nominal_red": 0.05, "nominal_green": 1.0, "nominal_blue": 0.05, "nominal_alpha": 0.35,
            "margin_red": 1.0, "margin_green": 0.05, "margin_blue": 0.05, "margin_alpha": 0.18,
        }
        values = {
            parameter.name: parameter.value
            for parameter in self.declare_parameters(
                "",
                [(name, default, ParameterDescriptor(read_only=True)) for name, default in defaults.items()],
            )
        }

        self._frame_id = values["frame_id"]
        self._nominal_box_topic = values["nominal_box_topic"]
        self._margin_box_topic = values["margin_box_topic"]
        self._nominal_footprint_topic = values["nominal_footprint_topic"]
        self._margin_footprint_topic = values["margin_footprint_topic"]
        self._planning_footprint_topic = values["planning_footprint_topic"]
        self._nominal_bounds = tuple(values[f"nominal_{axis}"] for axis in axes)
        self._margin_bounds = tuple(values[f"margin_{axis}"] for axis in axes)
        self._planning_bounds = (
            values["planning_xmin"], values["planning_xmax"],
            values["planning_ymin"], values["planning_ymax"],
            self._nominal_bounds[4], self._nominal_bounds[5],
        )
        self._footprint_z = values["footprint_z"]
        self._publish_rate_hz = values["publish_rate_hz"]
        colors = ("red", "green", "blue", "alpha")
        self._nominal_color = tuple(values[f"nominal_{color}"] for color in colors)
        self._margin_color = tuple(values[f"margin_{color}"] for color in colors)

        self._validate_parameters()

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self._nominal_box_pub = self.create_publisher(
            Marker,
            self._nominal_box_topic,
            latched_qos,
        )
        self._margin_box_pub = self.create_publisher(
            Marker,
            self._margin_box_topic,
            latched_qos,
        )

        self._nominal_footprint_pub = self.create_publisher(
            PolygonStamped,
            self._nominal_footprint_topic,
            latched_qos,
        )
        self._margin_footprint_pub = self.create_publisher(
            PolygonStamped,
            self._margin_footprint_topic,
            latched_qos,
        )

        self._planning_footprint_pub = self.create_publisher(
            PolygonStamped, self._planning_footprint_topic, latched_qos
        )

        self._timer = self.create_timer(
            1.0 / self._publish_rate_hz,
            self._publish_envelope,
        )

        self._publish_envelope()
        self._log_envelope()

    @staticmethod
    def _validate_bounds(name: str, bounds: BoundsTuple) -> None:
        xmin, xmax, ymin, ymax, zmin, zmax = bounds

        if not all(math.isfinite(value) for value in bounds):
            raise ValueError(f"{name}: bounds must be finite")
        if xmax <= xmin:
            raise ValueError(f"{name}: xmax must be greater than xmin")
        if ymax <= ymin:
            raise ValueError(f"{name}: ymax must be greater than ymin")
        if zmax <= zmin:
            raise ValueError(f"{name}: zmax must be greater than zmin")

    @staticmethod
    def _validate_color(name: str, color: Tuple[float, ...]) -> None:
        for value in color:
            if not 0.0 <= value <= 1.0:
                raise ValueError(
                    f"{name} RGBA components must be between 0 and 1"
                )

    def _validate_parameters(self) -> None:
        if not self._frame_id:
            raise ValueError("frame_id must not be empty")

        for topic_name, topic in (
            ("nominal_box_topic", self._nominal_box_topic),
            ("margin_box_topic", self._margin_box_topic),
            ("nominal_footprint_topic", self._nominal_footprint_topic),
            ("margin_footprint_topic", self._margin_footprint_topic),
            ("planning_footprint_topic", self._planning_footprint_topic),
        ):
            if not topic:
                raise ValueError(f"{topic_name} must not be empty")

        self._validate_bounds("nominal envelope", self._nominal_bounds)
        self._validate_bounds("margin envelope", self._margin_bounds)
        self._validate_bounds("planning envelope", self._planning_bounds)

        nxmin, nxmax, nymin, nymax, nzmin, _ = self._nominal_bounds
        mxmin, mxmax, mymin, mymax, mzmin, _ = self._margin_bounds

        if not (
            mxmin <= nxmin
            and mxmax >= nxmax
            and mymin <= nymin
            and mymax >= nymax
            and mzmin <= nzmin
        ):
            raise ValueError(
                "margin envelope must cover the nominal XY bounds and bottom"
            )

        if not 0.1 <= self._publish_rate_hz <= 100.0:
            raise ValueError("publish_rate_hz must be between 0.1 and 100")

        self._validate_color("nominal", self._nominal_color)
        self._validate_color("margin", self._margin_color)

    @staticmethod
    def _size_and_center(bounds: BoundsTuple):
        xmin, xmax, ymin, ymax, zmin, zmax = bounds

        size = (
            xmax - xmin,
            ymax - ymin,
            zmax - zmin,
        )
        center = (
            0.5 * (xmin + xmax),
            0.5 * (ymin + ymax),
            0.5 * (zmin + zmax),
        )

        return size, center

    def _log_envelope(self) -> None:
        nominal_size, nominal_center = self._size_and_center(
            self._nominal_bounds
        )
        margin_size, margin_center = self._size_and_center(
            self._margin_bounds
        )

        self.get_logger().info(
            "Nominal GREEN envelope: "
            f"size=({nominal_size[0]:.3f}, "
            f"{nominal_size[1]:.3f}, "
            f"{nominal_size[2]:.3f}) m, "
            f"center=({nominal_center[0]:.3f}, "
            f"{nominal_center[1]:.3f}, "
            f"{nominal_center[2]:.3f}) m"
        )

        self.get_logger().info(
            "Margin/FILTER RED envelope: "
            f"size=({margin_size[0]:.3f}, "
            f"{margin_size[1]:.3f}, "
            f"{margin_size[2]:.3f}) m, "
            f"center=({margin_center[0]:.3f}, "
            f"{margin_center[1]:.3f}, "
            f"{margin_center[2]:.3f}) m"
        )

    def _publish_envelope(self) -> None:
        stamp = self.get_clock().now().to_msg()

        self._nominal_box_pub.publish(
            self._make_box_marker(
                stamp=stamp,
                bounds=self._nominal_bounds,
                marker_id=0,
                namespace="robot_envelope_nominal",
                color=self._nominal_color,
            )
        )

        self._margin_box_pub.publish(
            self._make_box_marker(
                stamp=stamp,
                bounds=self._margin_bounds,
                marker_id=1,
                namespace="robot_envelope_margin",
                color=self._margin_color,
            )
        )

        self._nominal_footprint_pub.publish(
            self._make_footprint(
                stamp=stamp,
                bounds=self._nominal_bounds,
            )
        )

        self._margin_footprint_pub.publish(
            self._make_footprint(stamp=stamp, bounds=self._margin_bounds)
        )
        self._planning_footprint_pub.publish(
            self._make_footprint(stamp=stamp, bounds=self._planning_bounds)
        )

    def _make_box_marker(
        self,
        stamp,
        bounds: BoundsTuple,
        marker_id: int,
        namespace: str,
        color: Tuple[float, float, float, float],
    ) -> Marker:
        xmin, xmax, ymin, ymax, zmin, zmax = bounds
        red, green, blue, alpha = color

        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = self._frame_id

        marker.ns = namespace
        marker.id = marker_id
        marker.type = Marker.CUBE
        marker.action = Marker.ADD

        marker.pose.position.x = 0.5 * (xmin + xmax)
        marker.pose.position.y = 0.5 * (ymin + ymax)
        marker.pose.position.z = 0.5 * (zmin + zmax)
        marker.pose.orientation.w = 1.0

        marker.scale.x = xmax - xmin
        marker.scale.y = ymax - ymin
        marker.scale.z = zmax - zmin

        marker.color.r = red
        marker.color.g = green
        marker.color.b = blue
        marker.color.a = alpha

        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 0

        return marker

    def _make_footprint(
        self,
        stamp,
        bounds: BoundsTuple,
    ) -> PolygonStamped:
        xmin, xmax, ymin, ymax, _, _ = bounds

        polygon = PolygonStamped()
        polygon.header.stamp = stamp
        polygon.header.frame_id = self._frame_id

        polygon.polygon.points = [
            Point32(x=xmin, y=ymin, z=self._footprint_z),
            Point32(x=xmax, y=ymin, z=self._footprint_z),
            Point32(x=xmax, y=ymax, z=self._footprint_z),
            Point32(x=xmin, y=ymax, z=self._footprint_z),
        ]

        return polygon


def main(args: Optional[list[str]] = None) -> None:
    stop_requested = False

    def request_stop(_signal, _frame):
        nonlocal stop_requested
        stop_requested = True

    # Finish publishing the current set of markers and footprints before shutdown.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    handlers = {}
    try:
        for sig in (signal.SIGINT, signal.SIGTERM):
            handlers[sig] = signal.signal(sig, request_stop)
        node = StaticRobotEnvelope()
        try:
            while rclpy.ok() and not stop_requested:
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
        for sig, handler in handlers.items():
            signal.signal(sig, handler)


if __name__ == "__main__":
    main()
