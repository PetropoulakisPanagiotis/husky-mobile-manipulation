"""Exercise adapter logic and topic isolation on one ROS graph."""

from importlib.util import module_from_spec, spec_from_file_location
import math
from pathlib import Path
import time

from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from tf2_msgs.msg import TFMessage


spec = spec_from_file_location('adapter', Path(__file__).resolve().parents[1] / 'scripts/gt_odom_to_tf.py')
adapter = module_from_spec(spec)
spec.loader.exec_module(adapter)


def sample(sec, x):
    msg = Odometry()
    msg.header.stamp.sec = sec
    msg.header.stamp.nanosec = 123456789
    msg.header.frame_id = 'odom'
    msg.child_frame_id = 'base_forward_link'
    msg.pose.pose.position.x = x
    msg.pose.pose.position.z = 0.145
    msg.pose.pose.orientation.z = math.sqrt(0.5)
    msg.pose.pose.orientation.w = math.sqrt(0.5)
    msg.twist.twist.linear.y = 2.0
    msg.twist.twist.angular.x = 0.3
    msg.twist.twist.angular.y = -0.2
    msg.twist.twist.angular.z = 0.5
    return msg


def test_namespaces_modes_pause_reset():
    rclpy.init()
    executor = SingleThreadedExecutor()
    nodes = []
    received = {key: [] for ns in ('gt', 'gt2', 'wheel') for key in (ns, ns + '_tf')}
    try:
        for ns, mode, topic in [('gt', 'ground_truth', 'simulator/floating_base_state'),
                                ('gt2', 'ground_truth', 'simulator/floating_base_state'),
                                ('wheel', 'wheel', 'platform/odom')]:
            node = adapter.OdomAdapter(namespace=ns, cli_args=[
                '--ros-args', '-r', f'input_odom:={topic}', '-r', 'output_odom:=localization/odometry',
                '-r', '/tf:=tf', '-r', '/tf_static:=tf_static'],
                parameter_overrides=[Parameter('odom_mode', value=mode)])
            nodes.append(node)
            executor.add_node(node)
        observer = rclpy.create_node('observer')
        nodes.append(observer)
        executor.add_node(observer)
        inputs = {}
        for ns, topic in [('gt', 'simulator/floating_base_state'),
                          ('gt2', 'simulator/floating_base_state'), ('wheel', 'platform/odom')]:
            inputs[ns] = observer.create_publisher(Odometry, f'/{ns}/{topic}', 10)
            observer.create_subscription(Odometry, f'/{ns}/localization/odometry',
                                         lambda msg, key=ns: received[key].append(msg), 10)
            observer.create_subscription(TFMessage, f'/{ns}/tf',
                                         lambda msg, key=ns: received[key + '_tf'].extend(msg.transforms), 100)

        def wait_until(predicate, timeout=5.):
            deadline = time.monotonic() + timeout
            while not predicate() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.05)
            assert predicate()

        wait_until(lambda: all(p.get_subscription_count() == 1 for p in inputs.values())
                   and all(n.publisher.get_subscription_count() == 1 for n in nodes[:3])
                   and all(n.tf.pub_tf.get_subscription_count() == 1 for n in nodes[:2]))
        assert len(observer.get_publishers_info_by_topic('/gt/tf')) == 1
        assert len(observer.get_publishers_info_by_topic('/gt2/tf')) == 1
        assert not observer.get_publishers_info_by_topic('/wheel/tf')
        assert not observer.get_publishers_info_by_topic('/tf')
        for ns, x in [('gt', 4.), ('gt2', 17.), ('wheel', -8.)]:
            inputs[ns].publish(sample(5, x))
        wait_until(lambda: all(received[k] for k in ('gt', 'gt2', 'wheel', 'gt_tf', 'gt2_tf')))
        gt, wheel = received['gt'][0], received['wheel'][0]
        tf = received['gt_tf'][0]
        assert gt.pose == sample(5, 4.).pose
        assert gt.header == tf.header and gt.child_frame_id == tf.child_frame_id
        assert tf.transform.translation.x == 4.
        assert tf.transform.translation.z == 0.145
        assert tf.transform.rotation == gt.pose.pose.orientation
        assert (gt.twist.twist.linear.x, gt.twist.twist.linear.y, gt.twist.twist.linear.z) == pytest.approx((2., 0., 0.))
        assert gt.twist.twist.angular == sample(5, 4.).twist.twist.angular
        assert wheel == sample(5, -8.)
        assert received['gt2'][0].pose.pose.position.x == 17.
        assert received['gt2_tf'][0].transform.translation.x == 17.
        # The pinned world reset keeps simulation time; a changed pose at the
        # same stamp must not be discarded. Also exercise a backward clock jump.
        inputs['gt'].publish(sample(5, 4.))  # identical paused repeat
        inputs['gt'].publish(sample(5, 1.))  # changed pose, same time
        inputs['gt'].publish(sample(0, 1.))  # independent backward time jump
        wait_until(lambda: len(received['gt']) == 3 and len(received['gt_tf']) == 3)
        assert received['gt'][1].pose.pose.position.x == 1.
        assert received['gt'][1].header.stamp == gt.header.stamp
        reset = received['gt'][-1]
        assert reset.header.stamp == sample(0, 1.).header.stamp
        assert reset.pose.pose.position.x == 1.
        assert reset.twist.twist.linear.x == pytest.approx(2.)
        assert reset.header == received['gt_tf'][-1].header
        assert not received['wheel_tf']
        assert len(received['wheel']) == len(received['gt2']) == len(received['gt2_tf']) == 1
    finally:
        for node in nodes:
            executor.remove_node(node)
            node.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
