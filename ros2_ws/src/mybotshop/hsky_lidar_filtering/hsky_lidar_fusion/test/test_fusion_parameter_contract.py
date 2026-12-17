# Copyright 2026 petropoulakis
#
# Use of this source code is governed by a BSD-style
# license that can be found in the LICENSE file or at
# https://developers.google.com/open-source/licenses/bsd

"""Check Fusion startup overrides and parameter-service ownership."""

import os
from pathlib import Path
import signal
import subprocess
import uuid

import pytest
from rcl_interfaces.srv import GetParameters
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.srv import SetParametersAtomically
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
import yaml


EXECUTABLE = os.environ.get("HSKY_FUSION_TEST_EXECUTABLE")
PACKAGE = Path(__file__).resolve().parents[1]
pytestmark = pytest.mark.skipif(
    not EXECUTABLE, reason="Fusion test executable is supplied by CMake")


@pytest.mark.parametrize("legacy_name", ["tf_timeout", "max_input_age", "sync_slop"])
@pytest.mark.parametrize("include_new_name", [False, True])
@pytest.mark.parametrize("source", ["cli", "native_yaml"])
def test_startup_overrides_reject_legacy_time_names(
        tmp_path, legacy_name, include_new_name, source):
    parameters = {legacy_name: 0.25}
    if include_new_name:
        parameters[legacy_name + "_sec"] = 0.25
    command = [EXECUTABLE, "--ros-args"]
    if source == "native_yaml":
        config_file = tmp_path / "fusion.yaml"
        config_file.write_text(yaml.safe_dump({
            "/**/lidar_fusion": {"ros__parameters": parameters}}))
        command += ["--params-file", str(config_file)]
    else:
        for name, value in parameters.items():
            command += ["-p", name + ":=" + str(value)]
    environment = dict(os.environ, ROS_DOMAIN_ID="171", ROS_LOCALHOST_ONLY="1")
    result = subprocess.run(
        command, env=environment, capture_output=True, text=True, timeout=8, check=False)
    assert result.returncode == 1, result.stdout + result.stderr
    output = result.stdout + result.stderr
    assert "Unsupported Fusion parameter '" + legacy_name + "'" in output
    assert "use '" + legacy_name + "_sec'" in output


@pytest.mark.parametrize("name", ["tf_timeout_sec", "max_input_age_sec", "sync_slop_sec"])
def test_direct_overrides_apply_new_time_names(name):
    # A negative value must reach the existing numeric check rather than being
    # ignored as an undeclared override while the node spins with its default.
    environment = dict(os.environ, ROS_DOMAIN_ID="171", ROS_LOCALHOST_ONLY="1")
    result = subprocess.run(
        [EXECUTABLE, "--ros-args", "-p", name + ":=-0.25"], env=environment,
        capture_output=True, text=True, timeout=8, check=False)
    assert result.returncode == 1, result.stdout + result.stderr
    output = result.stdout + result.stderr
    assert name in output
    assert "finite" in output
    assert "Unsupported Fusion parameter" not in output


def test_legacy_custom_profile_fails_native_parser_instead_of_using_defaults(tmp_path):
    config_file = tmp_path / "legacy_fusion.yaml"
    config_file.write_text(yaml.safe_dump({"lidar_fusion": {
        "namespace": "fixture", "sync_slop_sec": 0.03,
        "topics": {"ouster": "legacy_input"}}}))
    environment = dict(os.environ, ROS_DOMAIN_ID="171", ROS_LOCALHOST_ONLY="1")
    result = subprocess.run(
        [EXECUTABLE, "--ros-args", "--params-file", str(config_file)],
        env=environment, capture_output=True, text=True, timeout=8, check=False)
    assert result.returncode != 0
    output = result.stdout + result.stderr
    assert "Couldn't parse params file" in output
    assert "ros__parameters" in output
    assert "PointCloud fusion ready" not in output


@pytest.fixture
def fusion_service_call(request, tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    context = Context()
    rclpy.init(context=context, domain_id=171)
    namespace = "/fusion_parameter_contract_" + uuid.uuid4().hex[:8]
    probe = Node(
        "parameter_probe", namespace=namespace, context=context,
        enable_rosout=False, start_parameter_services=False)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(probe)
    environment = dict(os.environ, ROS_DOMAIN_ID="171", ROS_LOCALHOST_ONLY="1")
    config_file = PACKAGE / "config" / "fusion.yaml"
    if hasattr(request, "param"):
        config_file = tmp_path / "custom_fusion.yaml"
        config_file.write_text(yaml.safe_dump({
            "/**/lidar_fusion": {"ros__parameters": request.param}}))
    process = subprocess.Popen(
        [EXECUTABLE, "--ros-args", "--params-file", str(config_file),
         "-r", "__ns:=" + namespace,
         "-p", "target_frame:=/base_footprint", "-p", "fixed_frame:=/odom"],
        env=environment, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        clients = {
            service_type: probe.create_client(service_type, namespace + "/lidar_fusion/" + name)
            for service_type, name in (
                (GetParameters, "get_parameters"),
                (SetParameters, "set_parameters"),
                (SetParametersAtomically, "set_parameters_atomically"))
        }
        for client in clients.values():
            assert client.wait_for_service(timeout_sec=10), (
                "Fusion parameter service unavailable; process exit=" + str(process.poll()))

        def call(service_type, request):
            future = clients[service_type].call_async(request)
            executor.spin_until_future_complete(future, timeout_sec=5)
            assert future.done(), "Fusion parameter request timed out"
            assert future.exception() is None, str(future.exception())
            return future.result()

        yield call
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            process.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.communicate(timeout=5)
        executor.shutdown()
        probe.destroy_node()
        context.shutdown()


def test_services_preserve_all_startup_values_and_normalized_frames(fusion_service_call):
    expected = {
        "ouster_topic": "sensors/lidar/ouster/points_downsampled",
        "hokuyo_topic": "sensors/lidar/hokuyo/points_self_filtered",
        "output_topic": "sensors/lidar/fused/points_merged",
        "target_frame": "base_footprint",
        "fixed_frame": "odom",
        "sync_queue_size": 10,
        "sync_slop_sec": 0.06,
        "tf_timeout_sec": 0.10,
        "max_input_age_sec": 0.5,
        "max_future_skew_sec": 0.10,
        "watchdog.enabled": True,
        "watchdog.timeout_sec": 0.5,
        "watchdog.check_rate_hz": 10.0,
    }
    names = list(expected)
    values = [Parameter(name, value=value).to_parameter_msg().value
              for name, value in expected.items()]
    initial = fusion_service_call(GetParameters, GetParameters.Request(names=names))
    assert initial.values == values

    for name, value in expected.items():
        same = fusion_service_call(SetParameters, SetParameters.Request(
            parameters=[Parameter(name, value=value).to_parameter_msg()]))
        assert same.results[0].successful, name + ": " + same.results[0].reason
        if isinstance(value, bool):
            changed_value = not value
        elif isinstance(value, str):
            changed_value = value + "_changed"
        else:
            changed_value = value + 1
        changed = fusion_service_call(SetParameters, SetParameters.Request(
            parameters=[Parameter(name, value=changed_value).to_parameter_msg()]))
        assert not changed.results[0].successful, name
        assert "restart" in changed.results[0].reason, name

    after = fusion_service_call(GetParameters, GetParameters.Request(names=names))
    assert after.values == initial.values


@pytest.mark.parametrize("fusion_service_call", [{
    "tf_timeout_sec": 0.025, "max_input_age_sec": 0.8,
    "sync_slop_sec": 0.03, "sync_queue_size": 7,
}], indirect=True)
def test_native_file_values_reach_runtime_parameters(fusion_service_call):
    expected = {
        "tf_timeout_sec": 0.025, "max_input_age_sec": 0.8,
        "sync_slop_sec": 0.03, "sync_queue_size": 7,
    }
    actual = fusion_service_call(GetParameters, GetParameters.Request(names=list(expected)))
    assert actual.values == [
        Parameter(name, value=value).to_parameter_msg().value for name, value in expected.items()]
    same = fusion_service_call(SetParameters, SetParameters.Request(parameters=[
        Parameter("tf_timeout_sec", value=0.025).to_parameter_msg()]))
    assert same.results[0].successful, same.results[0].reason
    changed = fusion_service_call(SetParameters, SetParameters.Request(parameters=[
        Parameter("tf_timeout_sec", value=0.10).to_parameter_msg()]))
    assert not changed.results[0].successful
    assert "restart" in changed.results[0].reason


def test_services_reject_type_unset_and_atomic_updates_but_allow_clock(fusion_service_call):
    names = ["target_frame", "tf_timeout_sec", "use_sim_time"]
    initial = fusion_service_call(GetParameters, GetParameters.Request(names=names))
    assert initial.values[2].bool_value is False
    for invalid in (
            Parameter("target_frame", value=123),
            Parameter("tf_timeout_sec", value="0.25"),
            Parameter("target_frame")):
        refused = fusion_service_call(SetParameters, SetParameters.Request(
            parameters=[invalid.to_parameter_msg()]))
        assert not refused.results[0].successful
        # Humble may reject static type changes/unsets before our callback.
        assert refused.results[0].reason
    unchanged = fusion_service_call(GetParameters, GetParameters.Request(names=names))
    assert unchanged.values == initial.values

    clock = fusion_service_call(SetParameters, SetParameters.Request(
        parameters=[Parameter("use_sim_time", value=True).to_parameter_msg()]))
    assert clock.results[0].successful, clock.results[0].reason
    refused_batch = fusion_service_call(SetParametersAtomically, SetParametersAtomically.Request(
        parameters=[
            Parameter("use_sim_time", value=False).to_parameter_msg(),
            Parameter("tf_timeout_sec", value=0.25).to_parameter_msg()]))
    assert not refused_batch.result.successful
    assert "restart" in refused_batch.result.reason
    after = fusion_service_call(GetParameters, GetParameters.Request(names=names))
    assert after.values[:2] == initial.values[:2]
    assert after.values[2].bool_value is True
