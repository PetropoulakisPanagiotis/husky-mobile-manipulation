"""Validate names exchanged by nodes in a composed launch."""

import re
from pathlib import Path

import yaml
from ament_index_python import packages
from hsky_common.launch_inputs import resolve_platform_file
from rclpy.exceptions import InvalidTopicNameException
from rclpy.validate_full_topic_name import validate_full_topic_name


def ros_parameter_overrides(path, node_name, namespace):
    """Read native YAML overrides for one node in RCL's file order."""
    with path.open(encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    node_fqn = '/' + '/'.join(part.strip('/') for part in (namespace, node_name) if part.strip('/'))
    selected = {}
    wildcard = {'*': r'/[^/]+', '**': r'(?:/[^/]+)*'}

    def collect_parameters(parameters, prefix=''):
        for name, value in parameters.items():
            key = f'{prefix}{name}'
            if isinstance(value, dict):
                collect_parameters(value, f'{key}.')
            else:
                selected[key] = value

    def collect_nodes(section, selector):
        for name, values in section.items():
            if name == 'ros__parameters':
                pattern = ''.join(wildcard.get(part, f'/{re.escape(part)}') for part in selector)
                if re.fullmatch(pattern, node_fqn):
                    collect_parameters(values)
            elif isinstance(values, dict):
                collect_nodes(values, (*selector, *name.strip('/').split('/')))

    if document is not None:
        if not isinstance(document, dict):
            raise RuntimeError(f'{path}: ROS parameter YAML must be a mapping')
        collect_nodes(document, ())
    return selected


def obstacle_config(config_file, namespace, topic_override=''):
    """Read the selected obstacle YAML once and return its path and effective output topic."""
    default_file = (Path(packages.get_package_share_directory('hsky_obstacle_filtering')) /
                    'config' / 'pointcloud_obstacle_filter.yaml').resolve()
    path = Path(resolve_platform_file(str(config_file or default_file), 'post_fusion_cleanup_config'))
    parameters = ros_parameter_overrides(path, 'pointcloud_obstacle_filter', namespace)
    if topic_override:
        return str(path), shared_topic(topic_override, 'obstacle_cloud_topic')
    if 'output_topic' not in parameters and path != default_file:
        parameters = ros_parameter_overrides(default_file, 'pointcloud_obstacle_filter', namespace)
    return str(path), shared_topic(parameters.get('output_topic'), f'{path}: output_topic')


def obstacle_output_topic(config_file, namespace, topic_override=''):
    """A topic-only consumer can use an explicit override without reading the filter YAML."""
    if topic_override:
        return shared_topic(topic_override, 'obstacle_cloud_topic')
    _, topic = obstacle_config(config_file, namespace)
    return topic


def shared_topic(value, argument):
    """Return a relative or absolute topic that multiple nodes can share."""
    if not isinstance(value, str) or not value:
        raise RuntimeError(f'{argument}: expected a nonempty ROS topic name, got {value!r}')
    if value.startswith('~') or '{' in value or '}' in value:
        raise RuntimeError(
            f'{argument}: {value!r} must be a shared ROS topic name; '
            'use a relative or absolute name without private syntax or substitutions')
    try:
        validate_full_topic_name(value if value.startswith('/') else f'/{value}')
    except InvalidTopicNameException as error:
        raise RuntimeError(f'{argument}: invalid shared ROS topic {value!r}: {error}') from error
    return value
