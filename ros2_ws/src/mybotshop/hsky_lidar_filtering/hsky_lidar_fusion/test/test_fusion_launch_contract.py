# Copyright 2026 petropoulakis
#
# Use of this source code is governed by a BSD-style
# license that can be found in the LICENSE file or at
# https://developers.google.com/open-source/licenses/bsd

"""Inspect standalone Fusion launch without starting ROS processes."""

import importlib.util
from pathlib import Path
from unittest.mock import patch

from ament_index_python import packages
from ament_index_python.packages import PackageNotFoundError
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
import pytest
import yaml


PACKAGE = Path(__file__).resolve().parents[1]


def load_launch():
    spec = importlib.util.spec_from_file_location(
        "fusion_launch_contract", PACKAGE / "launch" / "lidar_fusion.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def compose(package_shares=None, **overrides):
    module = load_launch()
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    shares = {"hsky_lidar_fusion": PACKAGE, **(package_shares or {})}

    def package_share(name):
        if name not in shares:
            raise PackageNotFoundError(name)
        return str(shares[name])

    argument_names = []
    with patch.object(module, "get_package_share_directory", side_effect=package_share), \
            patch.object(packages, "get_package_share_directory", side_effect=package_share), \
            patch.object(module, "Node") as constructor:
        description = module.generate_launch_description()
        for action in description.entities:
            if isinstance(action, DeclareLaunchArgument):
                argument_names.append(action.name)
                action.execute(context)
        module._launch_setup(context)
    assert constructor.call_count == 1
    return constructor.call_args.kwargs, argument_names


@pytest.mark.parametrize("clock,expected", [("auto", True), ("false", False), ("true", True)])
def test_standalone_launch_passes_native_file_and_clock_override(clock, expected):
    node, arguments = compose(mode="sim", use_sim_time=clock)
    assert "enabled" not in arguments
    assert node["package"] == "hsky_lidar_fusion"
    assert node["executable"] == "lidar_fusion_node"
    assert node["namespace"] == "husky"
    assert node["remappings"] == [("/tf", "tf"), ("/tf_static", "tf_static")]
    assert node["parameters"] == [
        str((PACKAGE / "config" / "fusion.yaml").resolve()), {"use_sim_time": expected}]


def test_standalone_topic_and_tf_scope_overrides_remain_available():
    node, _ = compose(
        namespace="fixture", ouster_topic="source_a", hokuyo_topic="source_b",
        output_topic="merged", use_namespaced_tf="false")
    assert node["namespace"] == "fixture"
    assert node["remappings"] == []
    parameters = node["parameters"][1]
    assert parameters["ouster_topic"] == "source_a"
    assert parameters["hokuyo_topic"] == "source_b"
    assert parameters["output_topic"] == "merged"


def test_custom_native_file_is_forwarded_without_copying_algorithm_defaults(tmp_path):
    config_file = tmp_path / "fusion.yaml"
    expected = {"tf_timeout_sec": 0.25, "max_input_age_sec": 0.8, "sync_slop_sec": 0.03}
    config_file.write_text(yaml.safe_dump({"/**/lidar_fusion": {"ros__parameters": expected}}))
    node, _ = compose(config_file=str(config_file))
    assert node["parameters"] == [str(config_file.resolve()), {"use_sim_time": True}]


@pytest.mark.parametrize("path_form", ["absolute", "relative", "home", "package", "spaces"])
def test_active_config_paths_use_checked_files(tmp_path, monkeypatch, path_form):
    name = "fusion profile.yaml" if path_form == "spaces" else "fusion.yaml"
    config_file = tmp_path / name
    config_file.write_text(yaml.safe_dump({
        "/**/lidar_fusion": {"ros__parameters": {"target_frame": "fixture_frame"}}}))
    monkeypatch.chdir(tmp_path)
    shares = {"fixture_config": tmp_path}
    value = str(config_file)
    if path_form == "relative":
        value = name
    elif path_form == "package":
        value = "package://fixture_config/" + name
    elif path_form == "home":
        value = "~/" + name
        # Mock the home expansion boundary; the resulting file is real.
        monkeypatch.setattr(
            Path, "expanduser", lambda path: config_file if str(path) == value else path)
    node, _ = compose(package_shares=shares, config_file=value)
    assert node["parameters"] == [str(config_file.resolve()), {"use_sim_time": True}]


@pytest.mark.parametrize("path_form", [
    "missing", "directory", "empty", "bad_scheme", "missing_package_name",
    "missing_relative", "absolute_relative", "missing_package",
])
def test_invalid_config_paths_fail_before_node_creation(tmp_path, monkeypatch, path_form):
    monkeypatch.chdir(tmp_path)
    values = {
        "missing": "missing.yaml", "directory": str(tmp_path), "empty": "",
        "bad_scheme": "package:/fixture_config/fusion.yaml",
        "missing_package_name": "package:///fusion.yaml",
        "missing_relative": "package://fixture_config/",
        "absolute_relative": "package://fixture_config//fusion.yaml",
        "missing_package": "package://missing_fixture/fusion.yaml",
    }
    value = values[path_form]
    with pytest.raises(RuntimeError) as failure:
        compose(config_file=value)
    assert "config_file" in str(failure.value)
    assert repr(value) in str(failure.value)
    if path_form in ("missing", "directory"):
        assert str(Path(value).resolve()) in str(failure.value)
