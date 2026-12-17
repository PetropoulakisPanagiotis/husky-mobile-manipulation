"""Pass a deflected Gazebo mimic joint through the adapter and Humble RSP."""

from contextlib import ExitStack
import math
import os
from pathlib import Path
import subprocess
import time
from uuid import uuid4

from ament_index_python.packages import get_package_prefix
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
import yaml


def test_measured_follower_overrides_ideal_mimic_in_rsp(tmp_path):
    executable = os.environ.get('GRIPPER_STATES_EXECUTABLE')
    if not executable:
        pytest.skip('Run the CMake test or set GRIPPER_STATES_EXECUTABLE')
    ns = '/gripper_tf_' + uuid4().hex
    model = """<robot name="gripper"><link name="base"/><link name="driver"/><link name="follower"/>
      <joint name="gripper_finger_joint" type="continuous">
        <parent link="base"/><child link="driver"/><axis xyz="0 0 1"/></joint>
      <joint name="gripper_left_inner_knuckle_joint" type="continuous">
        <parent link="base"/><child link="follower"/><axis xyz="0 0 1"/>
        <mimic joint="gripper_finger_joint" multiplier="-1"/></joint></robot>"""
    params = tmp_path / 'model.yaml'
    params.write_text(yaml.safe_dump({'/**': {'ros__parameters': {'robot_description': model}}}))
    common = ['--ros-args', '-r', '__ns:=' + ns, '--params-file', str(params)]
    rsp = Path(get_package_prefix('robot_state_publisher')) / 'lib/robot_state_publisher/robot_state_publisher'
    rclpy.init()
    with ExitStack() as stack:
        stack.callback(rclpy.shutdown)
        node = rclpy.create_node('measured_gripper_test', namespace=ns)
        stack.callback(node.destroy_node)
        for command in ([executable, *common], [rsp, *common, '-r', 'joint_states:=platform/rsp_joint_states',
                                                '-r', '/tf:=tf', '-r', '/tf_static:=tf_static']):
            process = stack.enter_context(subprocess.Popen(command))
            stack.callback(process.terminate)
        raw = node.create_publisher(JointState, 'platform/joint_states', 10)
        seen, frames = [], []
        node.create_subscription(JointState, 'platform/rsp_joint_states', seen.append, qos_profile_sensor_data)
        node.create_subscription(TFMessage, 'tf', lambda msg: frames.extend(msg.transforms), qos_profile_sensor_data)
        msg = JointState()
        msg.header.frame_id = 'source'
        msg.name = ['gripper_finger_joint', 'gripper_left_inner_knuckle_joint_mimic', 'other_mimic']
        msg.position, msg.velocity, msg.effort = [0.30, -0.70, 0.4], [0., -1., 0.], [0., 3., 0.]
        end = time.monotonic() + 10
        pair = None
        while time.monotonic() < end:
            msg.header.stamp = node.get_clock().now().to_msg()
            raw.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.03)
            pair = next(((state, transform) for transform in frames if transform.child_frame_id == 'follower'
                         for state in seen if state.header.stamp == transform.header.stamp), None)
            if pair:
                break
        assert pair
        output, follower = pair
        assert output.name == ['gripper_finger_joint', 'gripper_left_inner_knuckle_joint', 'other_mimic']
        assert output.header.frame_id == msg.header.frame_id
        assert (output.position, output.velocity, output.effort) == (msg.position, msg.velocity, msg.effort)
        rotation = follower.transform.rotation
        assert 2 * math.atan2(rotation.z, rotation.w) == pytest.approx(-0.70)
