#!/usr/bin/env python3
"""Publish canonical odometry and, in GT mode only, its matching TF."""

import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from hsky_mujoco.odom_math import world_to_body


class OdomAdapter(Node):
    def __init__(self, **kwargs):
        super().__init__('gt_odom_to_tf', **kwargs)
        self.mode = self.declare_parameter('odom_mode', 'ground_truth').value
        if self.mode not in ('ground_truth', 'wheel'):
            raise ValueError('odom_mode must be ground_truth or wheel')
        if self.resolve_topic_name('input_odom') == self.resolve_topic_name('output_odom'):
            raise ValueError('Odometry input and output must be distinct')
        self.publisher = self.create_publisher(Odometry, 'output_odom', 10)
        self.tf = TransformBroadcaster(self) if self.mode == 'ground_truth' else None
        self.subscription = self.create_subscription(Odometry, 'input_odom', self.on_odom, 10)
        self.last_msg = None

    def on_odom(self, msg):
        if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_forward_link':
            # Do not silently relabel a different body origin/orientation as the Husky base.
            self.get_logger().error('Expected odom -> base_forward_link, got '
                                    f'{msg.header.frame_id} -> {msg.child_frame_id}',
                                    throttle_duration_sec=5.0)
            return
        if self.tf is None:
            self.publisher.publish(msg)
            return

        pose = msg.pose.pose
        q = pose.orientation
        v = msg.twist.twist.linear
        a = msg.twist.twist.angular
        values = (pose.position.x, pose.position.y, pose.position.z, a.x, a.y, a.z)
        try:
            if not all(map(math.isfinite, values)):
                raise ValueError('Non-finite free-joint pose or angular velocity')
            v.x, v.y, v.z = world_to_body((q.x, q.y, q.z, q.w), (v.x, v.y, v.z))
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=5.0)
            return
        # No integration, finite differences or initial-pose state. Accept backward
        # stamps after a clock jump, and changed state at the same stamp after
        # a paused reset. Suppress only identical repeats during pause.
        if msg == self.last_msg:
            return
        self.last_msg = msg
        transform = TransformStamped()
        transform.header = msg.header
        transform.child_frame_id = msg.child_frame_id
        transform.transform.translation.x = pose.position.x
        transform.transform.translation.y = pose.position.y
        transform.transform.translation.z = pose.position.z
        transform.transform.rotation = q
        self.tf.sendTransform(transform)
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = None
    try:
        node = OdomAdapter()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
