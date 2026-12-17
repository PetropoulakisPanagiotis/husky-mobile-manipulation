#!/usr/bin/env python3

"""Start the Husky controllers, sensors, RViz and optional driving panel in MuJoCo."""

import xml.etree.ElementTree as ET
from functools import partial
from pathlib import Path
from typing import cast
from xml.dom.minidom import Document

import xacro
from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_prefix,
    get_package_share_directory,
)

from hsky_common.freeze_manipulator import freeze_manipulator, load_frozen_pose
from hsky_common.launch_inputs import read_launch_profile, resolve_platform_file
from hsky_mujoco.scene import (
    DEFAULT_SPAWN, LIDAR_BACKENDS, LIDAR_TOPICS, compose_scene, parse_lidar_noise, parse_spawn, read_world,
)
from launch import Action, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.event_handlers import OnProcessExit, OnProcessStart, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.utilities import make_namespace_absolute, prefix_namespace
from rclpy.validate_topic_name import validate_topic_name


TF_REMAPS = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
JOINT_STATES = 'platform/joint_states'
FLOATING_BASE_STATE = 'simulator/floating_base_state'
WHEEL_ODOM = 'platform/odom'


def _after_controller_spawn(event, context, *, viewer):
    return [viewer] if event.returncode == 0 and not context.is_shutdown else []


def generate_launch_description():
    pkg_hsky_mujoco = Path(get_package_share_directory('hsky_mujoco'))
    launch_defaults = read_launch_profile(pkg_hsky_mujoco / 'config/profiles/default_sim.yaml')

    def declare(name, description, *, choices=None):
        return DeclareLaunchArgument(name, default_value=launch_defaults[name], choices=choices, description=description)

    booleans = ['true', 'false']
    arguments = [
        # ROS runtime
        declare('namespace', 'Robot namespace prefix (e.g. /husky)'),

        # MuJoCo runtime
        declare('world',
                'Choose ground (default), tabletop, cafe or cafe_pick_place, or supply an MJCF path or '
                'package:// URI.'),
        declare('headless', 'Run MuJoCo without the simulator window', choices=booleans),
        declare('x', 'Initial base_forward_link world X (m)'),
        declare('y', 'Initial base_forward_link world Y (m)'),
        declare('z', 'Initial base_forward_link world Z (m), before settling'),
        declare('yaw', 'Initial base_forward_link world yaw (rad)'),
        declare('use_lidar',
                'Publish simulated lidar measurements and run the shared lidar filters',
                choices=booleans),
        declare('lidar_backend',
                'Scan the built-in Husky lidars using EGL/OpenGL or CPU ray casting. Worlds declaring their '
                'own sensors select the backend in their MJCF.',
                choices=list(LIDAR_BACKENDS)),
        declare('lidar_noise_stddev', 'Gaussian range noise standard deviation (m); zero disables noise'),
        declare('lidar_noise_seed', 'Reproducible unsigned 32-bit range-noise seed'),

        # Robot model
        declare('use_manipulator', 'Include the physical arm, gripper and optional wrist camera', choices=booleans),
        declare('use_manipulator_control', 'Enable arm/gripper control; false physically fixes the manipulator', choices=booleans),
        declare('frozen_pose_file', 'Shared navigation-only manipulator pose YAML'),
        declare('inertial_profile', 'Shared URDF mass/inertia profile', choices=['lightweight', 'physical']),
        declare('manipulator_inertial_profile', 'Arm, gripper and wrist payload inertials only',
                choices=['inherit', 'physical', 'lightweight']),
        declare('top_accessory',
                'Select the front storage box and lid configuration',
                choices=['none', 'basket', 'basket_lid']),
        declare('front_storage_box_divider',
                'Fit the removable divider in the front storage box',
                choices=booleans),
        declare('use_wrist_camera', 'Include the wrist camera in the robot model', choices=booleans),

        # URDF and ros2_control inputs
        declare('description_file', 'Path to the robot Xacro entry file'),
        declare('xarm_kinematics_file', 'Path to xArm kinematics YAML'),
        declare('xarm_dynamics_file', 'Path to xArm dynamics and initial-state YAML'),
        declare('controllers_config', 'Path to ros2_control controller YAML'),

        # Local odometry (same canonical interface as Gazebo).
        declare('odom_mode', 'Source of odom -> base_forward_link and local odometry',
                choices=['ground_truth', 'wheel']),
        declare('local_odom_topic', 'Robot-relative canonical local odometry output topic'),

        # Visualization and velocity commands
        declare('use_rviz', 'Open the robot and sensor view in RViz', choices=booleans),
        declare('use_twist_mux', 'Run Twist Mux and embed drive controls in the MuJoCo window', choices=booleans),
        declare('twist_mux_config', 'Shared simulation twist_mux policy YAML'),
    ]

    return LaunchDescription([
        *arguments,
        OpaqueFunction(function=_start_simulation, args=[pkg_hsky_mujoco]),
    ])


def _start_simulation(context, pkg_hsky_mujoco):
    try:
        get_package_prefix('mujoco_ros2_control')
    except PackageNotFoundError as error:
        raise RuntimeError(
            'Source the mujoco_ros2_control workspace built against MuJoCo 4 '
            'before launching hsky_mujoco. See the package README.'
        ) from error

    # Resolve each selected file once, including caller overrides from parent launches.
    args = context.launch_configurations
    parent_ns = args.get('ros_namespace')
    robot_ns = make_namespace_absolute(prefix_namespace(parent_ns, args['namespace']) or '/')
    scene = read_world(args['world'], pkg_hsky_mujoco)
    spawn = parse_spawn(args)
    lidar_noise = parse_lidar_noise(args)
    if not scene.is_fragment and spawn != DEFAULT_SPAWN:
        raise ValueError('Non-default x/y/z/yaw require a world fragment; standalone MJCF/MJB owns its spawn pose')
    has_arm = args['use_manipulator'] == 'true'
    if not scene.is_fragment and args['manipulator_inertial_profile'] != 'inherit':
        raise ValueError('manipulator_inertial_profile override requires a generated robot (world fragment)')
    with_arm = has_arm and args['use_manipulator_control'] == 'true'
    if not with_arm and (not scene.is_fragment or scene.pick_plugin):
        mode = 'Frozen manipulator' if has_arm else 'Arm-free model'
        raise ValueError(f'{mode} requires a non-pick world fragment; standalone MJCF/MJB and pick worlds are unsupported')
    description_path = Path(resolve_platform_file(args['description_file'], 'description_file'))
    controllers_config = resolve_platform_file(args['controllers_config'], 'controllers_config')
    headless = args['headless'] == 'true'
    odom_mode = args['odom_mode']
    local_odom_topic = args['local_odom_topic']
    # The canonical topic must not feed back into either odometry source.
    validate_topic_name(local_odom_topic)
    if local_odom_topic.startswith(('/', '~')) or local_odom_topic in (FLOATING_BASE_STATE, WHEEL_ODOM):
        raise ValueError('local_odom_topic must be a distinct robot-relative topic')
    mappings = {
        'namespace': robot_ns,
        'backend': 'mujoco',
        'inertial_profile': args['inertial_profile'],
        'manipulator_inertial_profile': args['manipulator_inertial_profile'],
        'use_control': 'true',
        'use_manipulator': args['use_manipulator'],
        'use_manipulator_control': str(with_arm).lower(),
        'top_accessory': args['top_accessory'],
        'front_storage_box_divider': args['front_storage_box_divider'],
        'use_wrist_camera': args['use_wrist_camera'] if has_arm else 'false',
        'controllers_config': controllers_config,
    }
    for key in ('xarm_kinematics_file', 'xarm_dynamics_file'):
        mappings[key] = resolve_platform_file(args[key], key)
    document = xacro.process_file(str(description_path), mappings=mappings)
    description = cast(Document, document).toxml()
    # The controller manager consumes the URDF even for a standalone MJCF or MJB.
    robot = ET.fromstring(description)
    if has_arm and not with_arm:
        pose = resolve_platform_file(args['frozen_pose_file'], 'frozen_pose_file')
        freeze_manipulator(robot, load_frozen_pose(pose))
        description = ET.tostring(robot, encoding='unicode')
    plugins = [plugin.text.strip() for plugin in robot.findall('ros2_control/hardware/plugin') if plugin.text]
    if len(robot.findall('ros2_control')) != 1 or plugins != ['mujoco_ros2_control/MujocoSystemInterface']:
        raise RuntimeError('description_file must provide one MuJoCo ros2_control hardware system')

    # A world can supply its own sensors. Add the defaults only to a Husky world fragment.
    lidars = scene.lidars
    sensors_file = None
    if args['use_lidar'] == 'false':
        lidars = {}
    elif scene.is_fragment and not lidars:
        links = {link.get('name') for link in robot.findall('link')}
        if {'ouster_link', 'os_lidar', 'front_hokuyo_link'} <= links:
            backend = args['lidar_backend']
            sensors_file = pkg_hsky_mujoco / 'sensors' / LIDAR_BACKENDS[backend].sensor_file
            lidars = dict.fromkeys(LIDAR_TOPICS, backend)

    model = scene.path
    actions: list[Action] = []
    if scene.is_fragment:
        model, temporary = compose_scene(robot, description_path.parent, scene.path, scene.arm_profile, sensors_file, spawn)
        if temporary is not None:
            actions.append(RegisterEventHandler(OnShutdown(
                on_shutdown=[OpaqueFunction(function=lambda _: temporary.cleanup())])))

    # Publish the same robot model to TF and the controller manager.
    rsp_node = Node(
        package='robot_state_publisher', executable='robot_state_publisher', namespace=robot_ns, output='screen',
        parameters=[{'robot_description': ParameterValue(description, value_type=str), 'use_sim_time': True}],
        remappings=[('joint_states', JOINT_STATES), *TF_REMAPS],
    )
    controller_manager = Node(
        package='mujoco_ros2_control', executable='ros2_control_node', namespace=robot_ns, output='screen',
        parameters=[controllers_config, {
            'use_sim_time': True,
            'mujoco_model': ParameterValue(str(model), value_type=str),
            'headless': headless,
        }],
        remappings=[
            ('~/robot_description', 'robot_description'),
            ('/joint_states', JOINT_STATES), ('joint_states', JOINT_STATES),
            ('/dynamic_joint_states', 'platform/dynamic_joint_states'),
            ('dynamic_joint_states', 'platform/dynamic_joint_states'),
            ('~/odom', WHEEL_ODOM), ('~/cmd_vel_unstamped', 'platform/cmd_vel_unstamped'),
            # The pinned bridge creates its internal node using process ROS arguments.
            ('/simulator/floating_base_state', FLOATING_BASE_STATE),
            *TF_REMAPS,
        ],
        on_exit=Shutdown(reason='MuJoCo controller manager exited'),
    )
    controller_spawner = Node(
        package='controller_manager', executable='spawner', namespace=robot_ns, output='screen',
        arguments=[
            'joint_state_broadcaster', 'platform_velocity_controller',
            *(['arm_traj_controller', 'gripper_controller'] if with_arm else []),
            '--param-file', controllers_config,
            '--param-file', str(pkg_hsky_mujoco / 'config' / (
                'controller_overrides.yaml' if odom_mode == 'ground_truth' else 'controller_overrides_wheel.yaml')),
            '--controller-manager-timeout', '30', '--switch-timeout', '10',
        ],
    )

    # Register before the spawner can exit, capturing this robot's view inside the launch scope.
    if args['use_rviz'] == 'true':
        view = pkg_hsky_mujoco / 'rviz/robot.rviz'
        viewer = Node(
            package='rviz2', executable='rviz2', name='rviz2', namespace=robot_ns, output='screen',
            arguments=['-d', str(view)], parameters=[{'use_sim_time': True}],
            remappings=[('joint_states', JOINT_STATES), *TF_REMAPS],
        )
        spawner_exit = OnProcessExit(
            target_action=controller_spawner, on_exit=partial(_after_controller_spawn, viewer=viewer))
        actions.append(RegisterEventHandler(spawner_exit))

    if args['use_twist_mux'] == 'true':
        mux_config = resolve_platform_file(args['twist_mux_config'], 'twist_mux_config')
        remaps = [('cmd_vel_out', 'platform/cmd_vel_unstamped'), ('/diagnostics', 'diagnostics')]
        if not headless:
            remaps.append(('gazebo_teleop/cmd_vel', 'mujoco_teleop/cmd_vel'))

            # The GLFW viewer belongs to this controller manager, even with multiple robots.
            def attach_panel(event, context):
                return [Node(
                    package='hsky_mujoco', executable='drive_panel', namespace=robot_ns,
                    parameters=[{'viewer_pid': event.pid}], additional_env={'QT_QPA_PLATFORM': 'xcb'},
                )]

            actions.append(RegisterEventHandler(OnProcessStart(
                target_action=controller_manager, on_start=attach_panel)))
        actions.append(Node(
            package='twist_mux', executable='twist_mux', name='twist_mux', namespace=robot_ns, output='screen',
            parameters=[mux_config, {'use_sim_time': True}], remappings=remaps,
        ))

    # Built-in CPU raycasts expose the same timestamped radial ranges as GPU.
    # Custom CPU models retain the upstream publisher and its original contract.
    bridge_settings = _bridge_settings(robot_ns, scene.pick_plugin, lidars, headless,
                                       lidar_noise, built_in=sensors_file is not None)
    odom_adapter = Node(
        package='hsky_mujoco', executable='gt_odom_to_tf', namespace=robot_ns, output='screen',
        parameters=[{'use_sim_time': True, 'odom_mode': odom_mode}],
        remappings=[('input_odom', FLOATING_BASE_STATE if odom_mode == 'ground_truth' else WHEEL_ODOM),
                    ('output_odom', local_odom_topic), *TF_REMAPS],
    )
    actions.extend([rsp_node, odom_adapter, GroupAction(actions=[*bridge_settings, controller_manager]),
                    controller_spawner])

    # Use the platform filters only for sensors present in this world.
    if lidars:
        filter_share = Path(get_package_share_directory('hsky_self_filtering_ros'))
        filters = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(filter_share / 'launch/lidar_filtering.launch.py')),
            launch_arguments={
                'mode': 'sim', 'namespace': robot_ns, 'use_sim_time': 'true',
                'use_namespaced_tf': 'true', 'robot_description': description,
                'use_ouster': str('ouster' in lidars).lower(),
                'use_hokuyo': str('hokuyo' in lidars).lower(),
                **({} if has_arm else {'ouster_self_filter_config':
                    'package://hsky_self_filtering_ros/config/ouster_sim_base_only.yaml'}),
            }.items(),
        )
        actions.append(GroupAction(actions=[filters]))

    return actions


def _bridge_settings(namespace, pick_plugin, lidars, headless, noise, *, built_in):
    """Settings scoped to the simulator's internal ROS plugin node."""
    parameters = {}
    if pick_plugin:
        parameters['mujoco_plugins.pick_scene.type'] = pick_plugin
    robot_ns = namespace.rstrip('/')
    for name, (frame, topic) in LIDAR_TOPICS.items():
        if name not in lidars:
            continue
        driver = LIDAR_BACKENDS[lidars[name]]
        prefix = f'mujoco_plugins.{driver.ros_instance}'
        shared_publisher = lidars[name] == 'gpu' or built_in
        parameters[f'{prefix}.type'] = (
            'hsky_mujoco/CpuLidarPublisher' if built_in and lidars[name] == 'cpu' else driver.ros_publisher)
        if shared_publisher:
            parameters[f'{prefix}.{name}.noise_stddev'] = noise[0]
            parameters[f'{prefix}.{name}.noise_seed'] = noise[1]
        parameters[f'{prefix}.{name}.frame_name'] = frame
        parameters[f'{prefix}.{name}.topic'] = f'{robot_ns}/{topic}'

    if not built_in and 'cpu' in lidars.values() and noise[0] != 0.0:
        print('[hsky_mujoco] Custom CPU LiDAR uses the upstream publisher; range-noise overrides are not applied.')
    settings: list[Action] = [SetParameter(name=key, value=value) for key, value in parameters.items()]
    if 'gpu' in lidars.values() and not headless:
        # The GLFW viewer uses GLX while the lidar workers use EGL in the same process.
        settings.append(SetEnvironmentVariable('__GLVND_DISALLOW_PATCHING', '1'))
    return settings
