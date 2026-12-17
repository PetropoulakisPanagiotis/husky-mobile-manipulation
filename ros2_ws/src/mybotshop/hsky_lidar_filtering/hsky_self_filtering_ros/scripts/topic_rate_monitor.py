#!/usr/bin/env python3
"""ROS 2 topic-rate / health monitor for Husky sensors.

All configured topics are subscribed to so the monitor can report the actual
observed Hz and message age for every topic that exists.

To minimize observer load:
- messages are received in raw/serialized mode (no Python deserialization);
- QoS is BEST_EFFORT;
- history is KEEP_LAST with depth=1, so old sensor messages are never queued.

Note: measuring the actual Hz of a PointCloud2 topic necessarily requires a
subscription to that topic. depth=1 minimizes buffering, but DDS still has to
deliver each serialized cloud to this process.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import sys
import time
from typing import Any, Deque, Optional

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rosidl_runtime_py.utilities import get_message



@dataclass
class TopicState:
    """Runtime state for one monitored topic."""

    configured_name: str
    resolved_name: str
    display_name: str
    type_name: str = ""
    subscription: Optional[Any] = None
    arrivals: Deque[float] = field(default_factory=deque)
    total_messages: int = 0
    last_arrival: Optional[float] = None
    discovery_error: str = ""


class TopicRateMonitor(Node):
    """Measure actual observed rates for all configured topics."""

    DEFAULT_TOPICS = [
        "sensors/lidar/ouster/points_raw",
        "sensors/lidar/ouster/points_self_filtered",
        "sensors/lidar/ouster/points_downsampled",
        "sensors/lidar/hokuyo/scan_raw",
        "sensors/lidar/hokuyo/points_self_filtered",
        "sensors/lidar/fused/points_merged",
        "sensors/lidar/fused/points_obstacles",
    ]

    def __init__(self) -> None:
        super().__init__("topic_rate_monitor")

        self.declare_parameter("namespace", "husky")
        self.declare_parameter("topics", self.DEFAULT_TOPICS)
        self.declare_parameter("refresh_period_sec", 1.0)
        self.declare_parameter("window_sec", 5.0)
        self.declare_parameter("stale_after_sec", 2.0)
        self.declare_parameter("discovery_period_sec", 1.0)
        self.declare_parameter("redraw_table", True)
        self.declare_parameter("strip_namespace", True)
        self.declare_parameter("topic_column_width", 48)

        self._robot_namespace = str(
            self.get_parameter("namespace").value
        ).strip().strip("/")
        self._topics = [
            str(topic).strip()
            for topic in self.get_parameter("topics").value
        ]
        self._refresh_period_sec = float(
            self.get_parameter("refresh_period_sec").value
        )
        self._window_sec = float(self.get_parameter("window_sec").value)
        self._stale_after_sec = float(
            self.get_parameter("stale_after_sec").value
        )
        self._discovery_period_sec = float(
            self.get_parameter("discovery_period_sec").value
        )
        self._redraw_table = bool(self.get_parameter("redraw_table").value)
        self._strip_namespace = bool(
            self.get_parameter("strip_namespace").value
        )
        self._topic_column_width = int(
            self.get_parameter("topic_column_width").value
        )
        self._validate_parameters()

        # Reflect the existing string normalization before freezing startup values.
        result = self.set_parameters_atomically([
            Parameter("namespace", value=self._robot_namespace),
            Parameter("topics", value=self._topics),
        ])
        if not result.successful:
            raise ValueError("Parameter normalization failed: " + result.reason)
        startup_values = {
            name: self.get_parameter(name).get_parameter_value()
            for name in (
                "namespace", "topics", "refresh_period_sec", "window_sec",
                "stale_after_sec", "discovery_period_sec", "redraw_table",
                "strip_namespace", "topic_column_width",
            )
        }

        def freeze_startup_parameters(updates):
            for parameter in updates:
                if (parameter.name in startup_values and
                        parameter.get_parameter_value() != startup_values[parameter.name]):
                    return SetParametersResult(
                        successful=False,
                        reason=f"Parameter '{parameter.name}' is fixed at startup; "
                        "restart the monitor to change it",
                    )
            return SetParametersResult(successful=True)

        self.add_on_set_parameters_callback(freeze_startup_parameters)

        # Minimal subscriber queue. A rate monitor never needs old sensor data.
        self._monitor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self._states = [
            TopicState(
                configured_name=topic,
                resolved_name=self._resolve_topic(topic),
                display_name=self._display_topic(topic),
            )
            for topic in self._topics
        ]

        self._last_render_line_count = 0
        self._tty_redraw = self._redraw_table and sys.stdout.isatty()

        self._discovery_timer = self.create_timer(
            self._discovery_period_sec,
            self._discover_topics,
        )
        self._print_timer = self.create_timer(
            self._refresh_period_sec,
            self._render,
        )

        # Try immediately so already-running topics do not wait for the first
        # discovery timer tick.
        self._discover_topics()

        self.get_logger().info(
            "Monitoring "
            f"{len(self._states)} topic(s) under namespace "
            f"'/{self._robot_namespace}'; "
            f"refresh={self._refresh_period_sec:.2f}s, "
            f"window={self._window_sec:.2f}s, "
            "QoS=BEST_EFFORT/KEEP_LAST(1), "
            "raw subscriptions enabled for all discovered topics"
        )

    def _validate_parameters(self) -> None:
        if not self._topics:
            raise ValueError("topics must contain at least one topic")
        if any(not topic for topic in self._topics):
            raise ValueError("topics must not contain empty names")
        if len(set(self._topics)) != len(self._topics):
            raise ValueError("topics must not contain duplicates")
        if self._refresh_period_sec <= 0.0:
            raise ValueError("refresh_period_sec must be > 0")
        if self._window_sec <= 0.0:
            raise ValueError("window_sec must be > 0")
        if self._stale_after_sec <= 0.0:
            raise ValueError("stale_after_sec must be > 0")
        if self._discovery_period_sec <= 0.0:
            raise ValueError("discovery_period_sec must be > 0")
        if self._topic_column_width < 16:
            raise ValueError("topic_column_width must be >= 16")
        if self._topic_column_width > 100:
            raise ValueError("topic_column_width must be <= 100")

    def _resolve_topic(self, topic: str) -> str:
        if topic.startswith("/"):
            return "/" + "/".join(part for part in topic.split("/") if part)

        parts = [part for part in (self._robot_namespace, topic) if part]
        return "/" + "/".join(part.strip("/") for part in parts)

    def _display_topic(self, topic: str) -> str:
        normalized = "/" + "/".join(
            part for part in topic.split("/") if part
        )

        if not self._strip_namespace:
            return normalized

        namespace_prefix = (
            f"/{self._robot_namespace}/" if self._robot_namespace else "/"
        )
        if normalized.startswith(namespace_prefix):
            return normalized[len(namespace_prefix):]

        if not topic.startswith("/"):
            return topic.strip("/")

        return normalized

    def _reset_subscription_state(self, state: TopicState) -> None:
        if state.subscription is not None:
            self.destroy_subscription(state.subscription)

        state.subscription = None
        state.arrivals.clear()
        state.total_messages = 0
        state.last_arrival = None

    def _discover_topics(self) -> None:
        graph = dict(self.get_topic_names_and_types())

        for state in self._states:
            discovered_types = graph.get(state.resolved_name, [])

            if not discovered_types:
                # If a publisher disappears, make sure an old subscription is
                # not left behind.
                self._reset_subscription_state(state)
                state.type_name = ""
                state.discovery_error = "WAIT_TYPE"
                continue

            unique_types = sorted(set(discovered_types))
            if len(unique_types) != 1:
                self._reset_subscription_state(state)
                state.type_name = ""
                state.discovery_error = "MULTI_TYPE"
                continue

            discovered_type = unique_types[0]

            # Existing correct subscription: nothing to do.
            if (
                state.subscription is not None
                and state.type_name == discovered_type
            ):
                state.discovery_error = ""
                continue

            # Type/mode changed: recreate subscription cleanly.
            self._reset_subscription_state(state)
            state.type_name = ""

            try:
                message_type = get_message(discovered_type)
                state.subscription = self.create_subscription(
                    message_type,
                    state.resolved_name,
                    lambda _raw, item=state: self._record_arrival(item),
                    self._monitor_qos,
                    raw=True,
                )
            except Exception:
                state.discovery_error = "TYPE_ERR"
                state.subscription = None
                state.type_name = ""
                continue

            state.type_name = discovered_type
            state.discovery_error = ""

    def _record_arrival(self, state: TopicState) -> None:
        now = time.monotonic()
        state.last_arrival = now
        state.total_messages += 1
        state.arrivals.append(now)
        self._prune(state, now)

    def _prune(self, state: TopicState, now: float) -> None:
        cutoff = now - self._window_sec
        while state.arrivals and state.arrivals[0] < cutoff:
            state.arrivals.popleft()

    @staticmethod
    def _format_age(age_sec: Optional[float]) -> str:
        if age_sec is None:
            return "--"
        if age_sec < 10.0:
            return f"{age_sec:.2f}s"
        if age_sec < 100.0:
            return f"{age_sec:.1f}s"
        if age_sec < 1000.0:
            return f"{age_sec:.0f}s"
        return "999+s"

    def _fit_topic(self, name: str) -> str:
        width = self._topic_column_width
        if len(name) <= width:
            return name
        tail_width = max(8, width // 2)
        head_width = width - tail_width - 3
        return f"{name[:head_width]}...{name[-tail_width:]}"

    def _rate_and_status(
        self,
        state: TopicState,
        now: float,
    ) -> tuple[str, str, str]:
        if state.subscription is None:
            status = state.discovery_error or "WAIT_TYPE"
            return "--", "--", status

        if state.last_arrival is None:
            return "--", "--", "NO_DATA"

        self._prune(state, now)
        age = now - state.last_arrival

        if age > self._stale_after_sec:
            return "0.00", self._format_age(age), "STALE"

        if len(state.arrivals) >= 2:
            elapsed = state.arrivals[-1] - state.arrivals[0]
            hz = (
                (len(state.arrivals) - 1) / elapsed
                if elapsed > 0.0
                else 0.0
            )
            hz_text = f"{hz:.2f}"
        else:
            hz_text = "--"

        return hz_text, self._format_age(age), "OK"

    def _build_table(self) -> list[str]:
        now = time.monotonic()
        width = self._topic_column_width
        header = (
            "SENSOR TOPIC RATE / HEALTH MONITOR  "
            f"refresh={self._refresh_period_sec:g}s  "
            f"window={self._window_sec:g}s"
        )
        columns = (
            f"{'TOPIC':<{width}}  "
            f"{'HZ':>8}  "
            f"{'AGE':>8}  "
            f"{'STATE':>12}"
        )
        rule = "-" * len(columns)

        lines = [header, columns, rule]
        for state in self._states:
            hz_text, age_text, status = self._rate_and_status(state, now)
            topic_text = self._fit_topic(state.display_name)
            lines.append(
                f"{topic_text:<{width}}  "
                f"{hz_text:>8}  "
                f"{age_text:>8}  "
                f"{status:>12}"
            )
        return lines

    def _render(self) -> None:
        lines = self._build_table()

        if self._tty_redraw and self._last_render_line_count > 0:
            sys.stdout.write(f"\x1b[{self._last_render_line_count}F")

        for line in lines:
            if self._tty_redraw:
                sys.stdout.write("\x1b[2K")
            sys.stdout.write(line + "\n")

        sys.stdout.flush()
        self._last_render_line_count = len(lines)

    def finish_terminal_output(self) -> None:
        if self._tty_redraw and self._last_render_line_count > 0:
            sys.stdout.write("\n")
            sys.stdout.flush()


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node: Optional[TopicRateMonitor] = None

    try:
        node = TopicRateMonitor()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.finish_terminal_output()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
