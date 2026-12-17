from shlex import split

from ament_index_python import packages
from launch import LaunchContext
from launch.substitutions import LaunchLogDir
import pytest
import yaml

from hsky_common.launch_inputs import (
    PlatformFile, read_launch_profile, relative_robot_namespace, resolve_platform_file, rviz_config,
)


@pytest.mark.parametrize('value, expected', [
    ('/fleet/robot/', 'fleet/robot'), ('robot', 'robot'), ('/', ''), ('', ''),
])
def test_robot_namespace_is_relative_to_the_launch_group(value, expected):
    assert relative_robot_namespace(value) == expected


@pytest.mark.parametrize('value', ['two robots', 'fleet//robot', "robot's_name", '2nd_robot'])
def test_invalid_namespace_is_reported_as_an_argument_error(value):
    with pytest.raises(RuntimeError, match='Invalid robot namespace'):
        relative_robot_namespace(value)


def test_profile_preserves_strings_and_normalizes_boolean_values(tmp_path):
    profile = tmp_path / 'default.yaml'
    profile.write_text('world: ""\nheadless: false\nuse_rviz: true\nrate: 10\n')
    assert read_launch_profile(profile) == {
        'world': '', 'headless': 'false', 'use_rviz': 'true', 'rate': '10',
    }
    profile.write_text('world: [ground, cafe]\n')
    with pytest.raises(RuntimeError, match='world.*scalar'):
        read_launch_profile(profile)
    profile.write_text('- ground\n')
    with pytest.raises(RuntimeError, match='YAML mapping'):
        read_launch_profile(profile)


@pytest.mark.parametrize('bad_name', ["''", '123', 'false'])
def test_launch_argument_names_must_be_strings(tmp_path, bad_name):
    profile = tmp_path / 'profile.yaml'
    profile.write_text(f'{bad_name}: true\n')
    with pytest.raises(RuntimeError, match='nonempty strings.*profile.yaml'):
        read_launch_profile(profile)


def test_file_argument_is_resolved_when_used(tmp_path, monkeypatch):
    context = LaunchContext()
    context.launch_configurations['file'] = '/unused/path'
    argument = PlatformFile('file', quote_for_command=True)
    file = tmp_path / 'two words.yaml'
    file.touch()
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv('HOME', str(tmp_path))
    monkeypatch.setattr(packages, 'get_package_share_directory', lambda _: str(tmp_path))
    for value in (str(file), file.name, f'~/{file.name}', f'package://fixture/{file.name}'):
        context.launch_configurations['file'] = value
        assert split(argument.perform(context)) == [str(file)]


@pytest.mark.parametrize('bad', [
    '', 'package:config.yaml', 'package://', 'package://fixture', 'package:///file',
    'package://fixture/', 'package://fixture//file', '/missing/config.yaml', '.',
])
def test_bad_files_name_the_argument(bad):
    with pytest.raises(RuntimeError, match='controllers_config'):
        resolve_platform_file(bad, 'controllers_config')


def test_namespace_override_keeps_original_layout(tmp_path, monkeypatch):
    monkeypatch.setattr(LaunchLogDir, 'perform', lambda self, context: str(tmp_path))
    view = tmp_path / 'robot.rviz'
    view.write_text('Visualization Manager:\n  Displays:\n'
                    '    - Class: moveit_rviz_plugin/MotionPlanning\n      Move Group Namespace: /one\n')
    context = LaunchContext()
    assert rviz_config(context, view, '/one') == view
    copy = rviz_config(context, view, '/two')
    assert copy != view and copy.parent == tmp_path
    for path, ns in ((view, '/one'), (copy, '/two')):
        display, = yaml.safe_load(path.read_text())['Visualization Manager']['Displays']
        assert display['Move Group Namespace'] == ns
