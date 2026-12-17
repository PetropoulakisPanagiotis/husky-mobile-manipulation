"""Load every shipped parameter file through the ROS parser and selector matcher."""

from pathlib import Path

import pytest
import rclpy
from rclpy.context import Context
from rclpy.node import Node
from rclpy.parameter import Parameter
import yaml


FAMILY = Path(__file__).resolve().parents[2]
FILES = [
    ('hsky_self_filtering_ros/config/ouster_sim.yaml', 'ouster_self_filter'),
    ('hsky_self_filtering_ros/config/ouster_sim_base_only.yaml', 'ouster_self_filter'),
    ('hsky_self_filtering_ros/config/hokuyo_sim.yaml', 'hokuyo_self_filter'),
    ('hsky_lidar_fusion/config/fusion.yaml', 'lidar_fusion'),
    ('hsky_obstacle_filtering/config/pointcloud_obstacle_filter.yaml', 'pointcloud_obstacle_filter'),
    ('hsky_self_filtering_ros/config/tools/topic_rate_monitor.yaml', 'topic_rate_monitor'),
]


def flattened(mapping, prefix=''):
    for name, value in mapping.items():
        key = prefix + name
        if isinstance(value, dict):
            yield from flattened(value, key + '.')
        else:
            yield key, value


@pytest.mark.parametrize('relative,node_name', FILES)
def test_shipped_files_apply_to_namespaced_nodes(relative, node_name, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '194')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    path = FAMILY / relative
    document = yaml.safe_load(path.read_text())
    assert list(document) == ['/**/' + node_name]
    entry = document['/**/' + node_name]
    assert list(entry) == ['ros__parameters']
    expected = dict(flattened(entry['ros__parameters']))
    assert expected
    context = Context()
    rclpy.init(args=['--ros-args', '--params-file', str(path)], context=context)
    node = None
    try:
        node = Node(node_name, namespace='/native_yaml_test/robot', context=context,
                    automatically_declare_parameters_from_overrides=True)
        for name, value in expected.items():
            actual = node.get_parameter(name)
            assert actual.type_ == Parameter(name, value=value).type_
            assert actual.value == value, (relative, name, actual.value, value)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown(context=context)
