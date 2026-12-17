#!/usr/bin/env python3
"""Publish a fixed arm/gripper JointState for TF visualization.

Use this only for a stationary simulated arm with no other joint state source.
This publisher does not constrain the model in the simulator.
"""

from __future__ import annotations

import math
from typing import Final

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import JointState


ARM_JOINT_NAMES: Final[tuple[str, ...]] = (
    "arm_joint1",
    "arm_joint2",
    "arm_joint3",
    "arm_joint4",
    "arm_joint5",
    "arm_joint6",
)
GRIPPER_JOINT_NAME: Final[str] = "gripper_finger_joint"


class FrozenManipulatorJointState(Node):
    """Publish a verified fixed manipulator state using the active ROS clock."""

    def __init__(self) -> None:
        super().__init__("frozen_manipulator_joint_state")

        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter("arm_joint1", 0.0)
        self.declare_parameter("arm_joint2", 0.0)
        self.declare_parameter("arm_joint3", 0.0)
        self.declare_parameter("arm_joint4", 0.0)
        self.declare_parameter("arm_joint5", 0.0)
        self.declare_parameter("arm_joint6", 0.0)
        self.declare_parameter(GRIPPER_JOINT_NAME, 0.0)

        rate_hz = float(self.get_parameter("publish_rate_hz").value)
        if not math.isfinite(rate_hz) or not (0.0 < rate_hz <= 100.0):
            raise ValueError(
                f"publish_rate_hz must be finite and in (0, 100], got {rate_hz}"
            )

        self._joint_names = list(ARM_JOINT_NAMES) + [GRIPPER_JOINT_NAME]
        self._positions = [
            self._read_finite_position(name) for name in self._joint_names
        ]

        # Offer reliable JointState data so robot_state_publisher can consume it
        # regardless of whether its subscription is reliable or best-effort.
        qos = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self._publisher = self.create_publisher(JointState, "joint_states", qos)
        self._timer = self.create_timer(1.0 / rate_hz, self._publish)

        pose_text = ", ".join(
            f"{name}={position:.6f}"
            for name, position in zip(self._joint_names, self._positions)
        )
        self.get_logger().warning(
            "FROZEN manipulator TF state enabled at "
            f"{rate_hz:.1f} Hz. This node does not command the arm. "
            "The simulated manipulator must remain at this pose: "
            f"{pose_text}"
        )

    def _read_finite_position(self, name: str) -> float:
        value = float(self.get_parameter(name).value)
        if not math.isfinite(value):
            raise ValueError(f"{name} must be finite, got {value!r}")
        return value

    def _publish(self) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self._joint_names
        msg.position = self._positions
        self._publisher.publish(msg)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    try:
        node = FrozenManipulatorJointState()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
