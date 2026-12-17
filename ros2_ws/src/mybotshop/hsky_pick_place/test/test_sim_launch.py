"""Exercise the public experiment launch interface as an operator."""
import os
from pathlib import Path
import re
import signal
import subprocess
import time
import uuid

from ament_index_python.packages import get_package_share_path
import rclpy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2

import pytest


LAUNCH = ['ros2', 'launch', 'hsky_pick_place', 'pick_place_sim.launch.py']


def stop_simulation(sim, launch_log):
    if sim.poll() is None:
        sim.send_signal(signal.SIGINT)
        try:
            sim.wait(timeout=18)
        except subprocess.TimeoutExpired:
            os.killpg(sim.pid, signal.SIGKILL)
            sim.wait()
            pytest.fail('Fortress launch did not stop after SIGINT')
    output = launch_log.read_text(errors='replace')
    started = set(re.findall(r'\[([^\]]+)\]: process started with pid \[(\d+)\]', output))
    clean = set(re.findall(r'\[([^\]]+)\]: process has finished cleanly \[pid (\d+)\]', output))
    assert sim.returncode == 0, output[-6000:]
    assert started and started == clean, f'Children without a clean exit: {started - clean}\n{output[-6000:]}'


def test_demo_help_lists_only_operator_settings():
    result = subprocess.run([*LAUNCH, '--show-args'], check=True, capture_output=True, text=True)
    assert set(re.findall(r"^    '([^']+)':$", result.stdout, re.MULTILINE)) == {
        'namespace', 'headless', 'render_engine', 'top_accessory', 'use_wrist_camera',
        'use_basket_camera', 'front_storage_box_divider', 'use_rviz',
    }
    assert re.search(r"'use_rviz':.*?\(default: 'false'\)", result.stdout, re.S)
    assert re.search(r"'use_wrist_camera':.*?\(default: 'false'\)", result.stdout, re.S)
    assert re.search(r"'use_basket_camera':.*?\(default: 'false'\)", result.stdout, re.S)
    assert re.search(r"'front_storage_box_divider':.*?\(default: 'true'\)", result.stdout, re.S)


@pytest.mark.parametrize('show_view', ['true', 'false'])
def test_demo_routes_rviz_only_to_moveit(show_view):
    import runpy
    from launch import LaunchContext
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

    demo = get_package_share_path('hsky_pick_place') / 'launch/pick_place_sim.launch.py'
    entry = runpy.run_path(str(demo))['start_tabletop_experiment']
    context = LaunchContext()
    options = dict(namespace='lab', headless='true', render_engine='ogre2',
                   top_accessory='basket', front_storage_box_divider='true',
                   use_wrist_camera='false', use_basket_camera='false', use_rviz=show_view)
    context.launch_configurations.update(options)
    simulation, motion_planner, _ = entry(context, list(options))
    def args(include):
        return next(perform_substitutions(context, normalize_to_list_of_substitutions(value)) for key, value in include.launch_arguments
                    if perform_substitutions(context, normalize_to_list_of_substitutions(key)) == 'use_rviz')

    assert args(simulation) == 'false'
    assert args(motion_planner) == show_view


@pytest.mark.parametrize('option', ['use_sim_time:=false', 'x:=-0.30', 'use_bucket_camera:=true'])
def test_demo_rejects_unsupported_options_before_spawning(option):
    result = subprocess.run([*LAUNCH, option], capture_output=True, text=True, timeout=10)
    log = result.stdout + result.stderr
    assert result.returncode != 0
    assert 'Unsupported tabletop demo argument(s): ' + option.split(':=')[0] in log
    assert 'process started with pid' not in log


@pytest.mark.parametrize('namespace,wrist,basket', [
    ('/', True, True),
    ('/', False, True),
    ('lab', True, False),
    ('/lab', False, True),
    ('/lab/robot_a', True, True),
    ('/lab/robot_a', True, False),
    ('/lab/robot_a', False, False),
])
def test_operator_receives_only_enabled_camera_streams(namespace, wrist, basket, tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', os.environ.get('HSKY_CAMERA_TEST_DOMAIN_ID', '93'))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('IGN_PARTITION', 'tabletop_camera_' + uuid.uuid4().hex)
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros'))
    # Exercise EGL software rendering in test runners without a GPU or X server.
    monkeypatch.setenv('LIBGL_ALWAYS_SOFTWARE', '1')
    monkeypatch.delenv('DISPLAY', raising=False)
    options = dict(namespace=namespace, headless='true', top_accessory='basket',
                   use_wrist_camera=str(wrist).lower(), use_basket_camera=str(basket).lower())
    use_parent = wrist and basket
    if use_parent:
        # Exercise root and /lab/robot_a through an enclosing launch group.
        parent_ns, robot = os.path.split(namespace)
        options['namespace'] = '/' + robot
        demo = get_package_share_path('hsky_pick_place') / 'launch/pick_place_sim.launch.py'
        parent = tmp_path / 'laboratory.launch.py'
        parent.write_text(f"""from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import PushRosNamespace

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('lab_session'),
        DeclareLaunchArgument('arm_joint_state_source', default_value='external'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        PushRosNamespace({parent_ns!r}),
        IncludeLaunchDescription(PythonLaunchDescriptionSource({str(demo)!r}),
                                 launch_arguments={options!r}.items()),
        LogInfo(msg=['sibling clock=', LaunchConfiguration('use_sim_time')]),
    ])
""")
        command = ['ros2', 'launch', str(parent), 'lab_session:=night']
    else:
        command = LAUNCH + [f'{name}:={value}' for name, value in options.items()]

    log = tmp_path / 'launch.log'
    with log.open('w') as file:
        simulator = subprocess.Popen(command, stdout=file, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init(args=[])
    ns = '/' + namespace.strip('/')
    reader = rclpy.create_node('camera_reader', namespace=ns)
    try:
        deadline = time.monotonic() + 65
        while log.read_text(errors='replace').count('Configured and activated') < 4:
            assert simulator.poll() is None and time.monotonic() < deadline, log.read_text()[-6000:]
            time.sleep(.2)

        if use_parent:
            assert 'sibling clock=false' in log.read_text()

        pick = subprocess.run(['ros2', 'run', 'hsky_pick_place', 'pick_place', '--namespace', namespace,
                               '--pick', '.48', '.02', '.10', '--place', '.48', '.12', '.10'],
                              text=True, capture_output=True, timeout=40)
        assert pick.returncode == 1 and 'Pickup differs from observed center' in pick.stderr, pick.stderr

        received = {}
        subscriptions = {}
        disabled = []

        def record_frame(topic, msg):
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if len(received[topic]) == 2 or stamp in received[topic]:
                return
            assert (msg.width, msg.height) == (640, 480)
            if isinstance(msg, Image):
                assert len(msg.data) == msg.step * msg.height > 0
            elif isinstance(msg, PointCloud2):
                assert len(msg.data) == msg.row_step * msg.height > 0
            else:
                assert msg.k[0] > 0
            received[topic].append(stamp)
            if len(received[topic]) == 2:
                # Stop decoding this stream so full-rate images cannot starve
                # the remaining point-cloud subscription in this one reader.
                reader.destroy_subscription(subscriptions.pop(topic))

        for camera, enabled in [('wrist_camera', wrist), ('basket_camera', basket)]:
            for stream, msg_type in [('color/image', Image), ('depth/image', Image),
                                     ('color/camera_info', CameraInfo), ('depth/camera_info', CameraInfo),
                                     ('points', PointCloud2)]:
                topic = f'{camera}/{stream}'
                if enabled:
                    received[topic] = []
                    subscriptions[topic] = reader.create_subscription(
                        msg_type, topic, lambda msg, t=topic: record_frame(t, msg), 2)
                else:
                    disabled.append(topic)

        deadline = time.monotonic() + 40
        while any(len(stamps) < 2 for stamps in received.values()) and time.monotonic() < deadline:
            rclpy.spin_once(reader, timeout_sec=.2)
        for topic, stamps in received.items():
            assert len(stamps) >= 2 and stamps[1] > stamps[0], (topic, stamps)
        assert all(reader.count_publishers(topic) == 0 for topic in disabled)
    finally:
        reader.destroy_node()
        rclpy.shutdown()
        stop_simulation(simulator, log)


def test_documented_experiment_dependencies():
    demo = Path(__file__).resolve().parents[1]
    workspace = demo.parents[3]
    launch = (demo / 'launch/pick_place_sim.launch.py').read_text()
    graph = (workspace / 'documentation/system_architecture.html').read_text()
    readme = (demo / 'README.md').read_text()

    dynamics = re.search(r"'xarm_dynamics_file': 'package://([^']+)'", launch).group(1)
    assert (demo.parent / dynamics).is_file()
    assert f'(../{dynamics})' in readme
    assert f"dynamics:'mybotshop/{dynamics}'" in graph
    assert "route('pickLaunch','dynamics','asset'" in graph
    gazebo = demo.parent / 'hsky_gazebo'
    template = 'config/sensors/rgbd_camera.yaml.in'
    assert (gazebo / template).is_file()
    assert template in (gazebo / 'CMakeLists.txt').read_text()
    assert f']({template})' in (gazebo / 'README.md').read_text()
    assert f"rgbdMapping:'mybotshop/hsky_gazebo/{template}'" in graph
    assert "wire('rsp','pickCli','robot_description" in graph
    assert "wire('pickCli','taskOwner','claim_pick_task" in graph
    assert "wire('jsb','pickCli','platform/joint_states" in graph
