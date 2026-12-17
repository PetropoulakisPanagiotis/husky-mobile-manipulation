#!/usr/bin/env python3
"""Visualize a saved, pose-specific COM estimate (not a live measurement)."""
import math

from geometry_msgs.msg import Point, PointStamped, TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


class CenterOfMassVisualizer(Node):
    def __init__(self):
        super().__init__('center_of_mass_visualizer')
        defaults = {
            'estimate_valid': False, 'estimate_kind': 'nominal_urdf',
            'top_accessory': 'none', 'inertial_profile': 'unknown', 'mass_source': 'unknown',
            'parent_frame': 'base_footprint', 'total_mass_kg': 0.0,
            'com_x': 0.0, 'com_y': 0.0, 'com_z': 0.0,
            'publish_hz': 2.0, 'sphere_diameter_m': 0.08,
            'axis_length_m': 0.18, 'show_axes': True,
            'publish_tf': False, 'com_frame': '',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.cfg = {name: self.get_parameter(name).value for name in defaults}
        if not self.cfg['estimate_valid']:
            self.get_logger().warning('No COM estimate generated. Run compute_center_of_mass.py; publishing disabled.')
            return
        self.mode = ('physical' if self.cfg['estimate_kind'] ==
                     'unvalidated_physical_estimate' else 'nominal')
        self.xyz = tuple(float(self.cfg[k]) for k in ('com_x', 'com_y', 'com_z'))
        self.frame = self.cfg['parent_frame']
        if not self.frame or self.frame.startswith('/'):
            raise ValueError('parent_frame must be a nonempty TF frame without a leading slash')
        if not all(math.isfinite(v) for v in self.xyz):
            raise ValueError('COM must be finite')
        for name in ('total_mass_kg', 'publish_hz', 'sphere_diameter_m', 'axis_length_m'):
            if not math.isfinite(self.cfg[name]) or self.cfg[name] <= 0:
                raise ValueError(f'{name} must be finite and positive')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(MarkerArray, 'mass_properties/markers', qos)
        self.point_pub = self.create_publisher(PointStamped, 'mass_properties/center_of_mass', qos)
        if self.cfg['publish_tf']:
            child = self.cfg['com_frame'] or f'{self.mode}_center_of_mass'
            if not child or child.startswith('/') or child == self.frame:
                raise ValueError('com_frame must be a distinct TF frame without a leading slash')
            self.broadcaster = StaticTransformBroadcaster(self)
            transform = TransformStamped()
            transform.header.frame_id = self.frame
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.child_frame_id = child
            transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = self.xyz
            transform.transform.rotation.w = 1.0
            self.broadcaster.sendTransform(transform)
        self.timer = self.create_timer(1.0 / self.cfg['publish_hz'], self.publish_estimate)
        self.get_logger().info(f'Saved {self.cfg["estimate_kind"]} COM: {self.xyz} m in {self.frame}; '
                               f'modeled mass {self.cfg["total_mass_kg"]:.3f} kg. Not updated with arm motion.')

    def marker(self, stamp, marker_id, kind, color):
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = stamp
        m.ns = f'{self.mode}_com'
        m.id = marker_id
        m.type = kind
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = color
        m.frame_locked = True
        return m

    def publish_estimate(self):
        stamp = self.get_clock().now().to_msg()
        x, y, z = self.xyz
        point = PointStamped()
        point.header.frame_id = self.frame
        point.header.stamp = stamp
        point.point = Point(x=x, y=y, z=z)
        self.point_pub.publish(point)
        color = (1.0, 0.8, 0.0, 1.0) if self.mode == 'nominal' else (0.2, 0.9, 0.4, 1.0)
        sphere = self.marker(stamp, 0, Marker.SPHERE, color)
        sphere.pose.position = point.point
        sphere.scale.x = sphere.scale.y = sphere.scale.z = self.cfg['sphere_diameter_m']
        label = self.marker(stamp, 1, Marker.TEXT_VIEW_FACING, color)
        label.pose.position = Point(x=x, y=y, z=z+0.12)
        label.scale.z = 0.035
        label.text = f'{self.mode.capitalize()} COM: {self.cfg["total_mass_kg"]:.1f} kg'
        markers = [sphere, label]
        if self.cfg['show_axes']:
            length = self.cfg['axis_length_m']
            for i, delta, color in [(2, (length, 0., 0.), (1., 0., 0., 1.)),
                                    (3, (0., length, 0.), (0., 1., 0., 1.)),
                                    (4, (0., 0., length), (0., 0.4, 1., 1.))]:
                arrow = self.marker(stamp, i, Marker.ARROW, color)
                arrow.points = [point.point, Point(x=x+delta[0], y=y+delta[1], z=z+delta[2])]
                arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.012, 0.025, 0.04
                markers.append(arrow)
        self.marker_pub.publish(MarkerArray(markers=markers))


def main(args=None):
    rclpy.init(args=args)
    try:
        node = CenterOfMassVisualizer()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
