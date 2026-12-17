"""Check the standalone obstacle launch without starting ROS processes."""

import importlib.util
from pathlib import Path
from unittest.mock import patch

from ament_index_python.packages import PackageNotFoundError
from hsky_robot_envelope import load_envelope
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import pytest
import yaml


PACKAGE = Path(__file__).resolve().parents[1]
FAMILY = PACKAGE.parent
MYBOTSHOP = FAMILY.parent
ENVELOPE_FILE = MYBOTSHOP / 'hsky_robot_envelope/config/robot_envelope.yaml'


def load_launch():
    spec = importlib.util.spec_from_file_location(
        'obstacle_filter_launch', PACKAGE / 'launch' / 'pointcloud_obstacle_filter.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def compose(package_shares=None, **overrides):
    module = load_launch()
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    shares = {
        'hsky_obstacle_filtering': PACKAGE,
        'hsky_robot_envelope': MYBOTSHOP / 'hsky_robot_envelope',
        **(package_shares or {}),
    }

    def package_share(name):
        if name not in shares:
            raise PackageNotFoundError(name)
        return str(shares[name])

    with patch.object(module, 'get_package_share_directory', side_effect=package_share), \
            patch('ament_index_python.packages.get_package_share_directory', side_effect=package_share), \
            patch.object(module, 'Node', side_effect=lambda **kwargs: kwargs):
        for action in module.generate_launch_description().entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
        node, = module._launch_setup(context)
    return node


def test_standalone_uses_own_config_and_shared_bounds():
    node = compose()
    envelope = load_envelope(ENVELOPE_FILE)
    bounds = envelope.bounds_3d()
    assert node['package'] == 'hsky_obstacle_filtering'
    assert node['executable'] == 'pointcloud_obstacle_filter_node'
    assert node['parameters'][0] == str(PACKAGE / 'config/pointcloud_obstacle_filter.yaml')
    assert node['parameters'][1]['filter_frame'] == envelope.frame_id
    assert node['parameters'][1]['envelope.min'] == [bounds.xmin, bounds.ymin, bounds.zmin]
    assert node['parameters'][1]['envelope.max'] == [bounds.xmax, bounds.ymax, bounds.zmax]


def test_namespace_clock_and_custom_config_are_forwarded(tmp_path):
    config_file = tmp_path / 'filter.yaml'
    config_file.write_text((PACKAGE / 'config/pointcloud_obstacle_filter.yaml').read_text())
    node = compose(namespace='custom_robot', use_sim_time='true', config_file=str(config_file))
    assert node['namespace'] == 'custom_robot'
    assert node['parameters'][1]['use_sim_time'] is True
    assert node['parameters'][0] == str(config_file)


def test_package_uri_selects_shared_envelope():
    expected = compose()
    actual = compose(
        robot_envelope_config='package://hsky_robot_envelope/config/robot_envelope.yaml')
    assert actual['parameters'] == expected['parameters']


@pytest.mark.parametrize('argument_name', ['config_file', 'robot_envelope_config'])
@pytest.mark.parametrize('path_form', ['absolute', 'relative', 'home', 'package', 'spaces'])
def test_active_paths_resolve_to_checked_files(tmp_path, monkeypatch, argument_name, path_form):
    name = 'custom profile.yaml' if path_form == 'spaces' else 'profile.yaml'
    profile = tmp_path / name
    if argument_name == 'config_file':
        profile.write_text((PACKAGE / 'config/pointcloud_obstacle_filter.yaml').read_text())
    else:
        envelope = yaml.safe_load(ENVELOPE_FILE.read_text())
        envelope['robot_envelope']['frame_id'] = 'fixture_frame'
        profile.write_text(yaml.safe_dump(envelope))
    monkeypatch.chdir(tmp_path)
    value = str(profile)
    if path_form == 'relative':
        value = name
    elif path_form == 'package':
        value = 'package://fixture_config/' + name
    elif path_form == 'home':
        value = '~/' + name
        # Mock home expansion without changing the process HOME; input files are real.
        monkeypatch.setattr(
            Path, 'expanduser', lambda path: profile if str(path) == value else path)
    node = compose(package_shares={'fixture_config': tmp_path}, **{argument_name: value})
    if argument_name == 'config_file':
        assert node['parameters'][0] == str(profile.resolve())
    else:
        assert node['parameters'][1]['filter_frame'] == 'fixture_frame'


@pytest.mark.parametrize('argument_name', ['config_file', 'robot_envelope_config'])
@pytest.mark.parametrize('path_form', [
    'missing', 'directory', 'bad_scheme', 'missing_package_name',
    'missing_relative', 'absolute_relative', 'missing_package',
])
def test_invalid_paths_stop_launch(tmp_path, monkeypatch, argument_name, path_form):
    monkeypatch.chdir(tmp_path)
    values = {
        'missing': 'missing.yaml', 'directory': str(tmp_path),
        'bad_scheme': 'package:/fixture_config/profile.yaml',
        'missing_package_name': 'package:///profile.yaml',
        'missing_relative': 'package://fixture_config/',
        'absolute_relative': 'package://fixture_config//profile.yaml',
        'missing_package': 'package://missing_fixture/profile.yaml',
    }
    value = values[path_form]
    with pytest.raises(RuntimeError) as failure:
        compose(**{argument_name: value})
    assert argument_name in str(failure.value)
    assert repr(value) in str(failure.value)
    if path_form in ('missing', 'directory'):
        assert str(Path(value).resolve()) in str(failure.value)


def test_required_config_does_not_accept_blank():
    with pytest.raises(RuntimeError, match='config_file must name a file'):
        compose(config_file='')
