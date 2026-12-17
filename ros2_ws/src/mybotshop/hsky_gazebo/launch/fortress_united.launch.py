#!/usr/bin/env python3

import os
import xml.etree.ElementTree as ET
from functools import partial
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from hsky_common.freeze_manipulator import freeze_manipulator, load_frozen_pose
from hsky_common.launch_inputs import (
    PlatformFile, read_launch_profile, relative_robot_namespace, research_world_share,
    resolve_platform_file, resolve_world_alias,
)
from hsky_self_filtering_ros import LIDAR_ARGUMENTS
from launch import LaunchDescription, SomeSubstitutionsType
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    RegisterEventHandler,
    LogInfo,
    OpaqueFunction,
    SetLaunchConfiguration,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    AndSubstitution, Command, EnvironmentVariable, EqualsSubstitution, FindExecutable, IfElseSubstitution,
    LaunchConfiguration, NotEqualsSubstitution, NotSubstitution, OrSubstitution, PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.utilities import prefix_namespace


def _prepare_platform_inputs(context, arm_control):
    args = context.launch_configurations
    if 'use_bucket_camera' in args:
        raise RuntimeError('Unknown camera switch use_bucket_camera; use use_basket_camera')
    args['namespace'] = relative_robot_namespace(args['namespace'])
    # ROS nodes inherit the parent namespace. Gazebo model and topic names do not.
    args['gazebo_namespace'] = prefix_namespace(args.get('ros_namespace'), args['namespace']).strip('/')
    has_arm = args['use_manipulator'] == 'true'
    if (has_arm and args['manipulator_inertial_profile'] != 'inherit'
            and args['use_center_of_mass'] == 'true'):
        raise RuntimeError('Manipulator inertial override requires an offline custom COM report; '
                           'disable the saved COM visualizer')
    if not has_arm:
        # Normalize before evaluating any launch conditions or expanding Xacro.
        if args['initial_pose'] != 'none' or args['arm_joint_state_source'] == 'external':
            raise RuntimeError('Arm-free model cannot execute initial_pose or use external arm JointState')
        if Path(args['world']).name in ('pick_place.sdf', 'cafe_pick_place.sdf'):
            raise RuntimeError('Arm-free model is incompatible with pick/place worlds')
        if args['use_center_of_mass'] == 'true' and args['center_of_mass_config'] == 'auto':
            raise RuntimeError('Arm-free model requires an explicit matching center_of_mass_config')
        args.update(use_manipulator_control='false', use_wrist_camera='false', initialize_gripper='false')
        if args['ouster_self_filter_config'] in ('', 'package://hsky_self_filtering_ros/config/ouster_sim.yaml'):
            args['ouster_self_filter_config'] = 'package://hsky_self_filtering_ros/config/ouster_sim_base_only.yaml'
    with_arm = arm_control.evaluate(context)
    if args['arm_joint_state_source'] == 'external' and with_arm:
        raise RuntimeError(
            'arm_joint_state_source:=external requires local Arm Control to be disabled'
        )
    if has_arm and args['use_manipulator_control'] == 'false' and args['arm_joint_state_source'] == 'auto':
        if args['initial_pose'] != 'none':
            raise RuntimeError('Frozen manipulator cannot execute initial_pose; use frozen_pose_file instead')
        if Path(args['world']).name == 'pick_place.sdf':
            raise RuntimeError('Frozen manipulator is incompatible with the pick/place world')
    if args['xarm_dynamics_file'] == 'auto':
        profile = 'default.yaml' if with_arm else 'default_rigid.yaml'
        args['xarm_dynamics_file'] = 'package://hsky_description/urdf/config/xarm6/dynamics/' + profile


def _expand_platform_description(context, command):
    args = context.launch_configurations
    description = command.perform(context)
    # External JointState is a distinct articulated mode, not a physical freeze.
    if (args['use_manipulator'] == 'true' and args['use_manipulator_control'] == 'false'
            and args['arm_joint_state_source'] == 'auto'):
        robot = ET.fromstring(description)
        path = resolve_platform_file(args['frozen_pose_file'], 'frozen_pose_file')
        freeze_manipulator(robot, load_frozen_pose(path))
        description = ET.tostring(robot, encoding='unicode')
    args['platform_robot_description'] = description


def _after_robot_spawn(event, context, *, actions):
    if context.is_shutdown:
        return []
    if event.returncode != 0:
        raise RuntimeError(f'Gazebo robot spawn failed (exit {event.returncode})')
    return actions


def generate_launch_description():
    pkg_hsky_gazebo = get_package_share_directory('hsky_gazebo')
    pkg_hsky_description = get_package_share_directory('hsky_description')
    pkg_hsky_self_filtering_ros = get_package_share_directory('hsky_self_filtering_ros')
    default_profile = Path(pkg_hsky_gazebo) / 'config/profiles/default_sim.yaml'
    launch_defaults = read_launch_profile(default_profile)

    gui_config = PathJoinSubstitution([pkg_hsky_gazebo, 'config', 'simulation', 'gui.config'])

    def declare(name, description, *, choices=None):
        return DeclareLaunchArgument(name, default_value=launch_defaults[name], choices=choices, description=description)

    booleans = ['true', 'false']
    arguments = [
        # ROS runtime
        declare('namespace', 'Robot namespace prefix (e.g. /husky)'),
        declare('use_sim_time', 'use_sim_time', choices=booleans),

        # Gazebo runtime
        declare('world', 'Gazebo world filename, path, package URI or hsky_worlds alias'),
        declare('auto_start', 'Auto-start Gazebo simulation', choices=booleans),
        declare('headless', 'Run Gazebo server-only without the graphical client', choices=booleans),
        declare('render_engine',
                'Gazebo rendering engine (use ogre for WSL compatibility)',
                choices=['ogre', 'ogre2']),

        # Spawn pose
        declare('x', 'x component of the robot pose.'),
        declare('y', 'y component of the robot pose.'),
        declare('z', 'z component of the robot pose.'),
        declare('yaw', 'yaw component of the robot pose.'),

        # System components
        declare('use_control', 'Enable all ros2_control blocks and controller spawners', choices=booleans),
        declare('initialize_gripper', 'Send the startup gripper position', choices=booleans),
        declare('use_manipulator', 'Include the physical arm, gripper and optional wrist camera', choices=booleans),
        declare('use_manipulator_control',
                'Enable arm/gripper control; false with auto physically fixes the manipulator', choices=booleans),
        declare('frozen_pose_file', 'Shared navigation-only manipulator pose YAML'),
        declare('arm_joint_state_source',
                'Auto uses control feedback or physical fixed joints; external retains articulated joints.',
                choices=['auto', 'external']),
        declare('use_imu', 'Enable the simulated IMU and its bridge', choices=booleans),
        declare('use_hokuyo', 'Enable the simulated Hokuyo lidar and its bridge', choices=booleans),
        declare('use_hokuyo_self_filter',
                'Run the hsky_self_filtering_ros Hokuyo static-box filter. Ignored when use_hokuyo=false.',
                choices=booleans),
        declare('hokuyo_self_filter_config', 'Hokuyo SelfFilter parameters.'),
        declare('use_ouster', 'Enable the simulated Ouster lidar and its bridge', choices=booleans),
        declare('use_ouster_imu',
                'Enable the simulated Ouster-mounted IMU and its ROS bridge. Ignored when use_ouster=false.',
                choices=booleans),
        declare('use_ouster_self_filter',
                'Run the Ouster URDF/TF SelfFilter when its sensor is enabled.',
                choices=booleans),
        declare('ouster_self_filter_config', 'Ouster SelfFilter parameters.'),

        declare('use_lidar_fusion',
                'Fuse the filtered Ouster and filtered Hokuyo PointCloud2 outputs. Both LiDAR sources must be '
                'enabled.',
                choices=booleans),
        declare('post_fusion_cleanup_config', 'Obstacle Filter parameters after Fusion.'),
        declare('lidar_fusion_config',
                'Filtered Ouster + Hokuyo PointCloud2 fusion YAML owned by hsky_lidar_fusion.'),
        declare('obstacle_cloud_topic',
                'Shared final obstacle cloud Topic. Empty uses the Obstacle Filter YAML.'),

        declare('use_robot_envelope',
                'Publish the shared nominal/padded 3D robot envelope and 2D footprints for visualization and '
                'downstream consumers.',
                choices=booleans),
        declare('robot_envelope_config', 'Shared simulation robot-envelope YAML owned by hsky_robot_envelope.'),
        declare('use_wrist_camera', 'Enable the simulated wrist camera and its bridges', choices=booleans),
        declare('use_basket_camera',
                'Enable the basket RGB-D sensor and its bridges when a basket is installed.',
                choices=booleans),
        declare('use_wheel_slip', 'Enable empirical WheelSlip compliance (native contact friction is always active)',
                choices=booleans),
        declare('use_wheel_contacts',
                'Enable simulated wheel contact sensors and their bridge',
                choices=booleans),
        declare('top_accessory',
                'Select the front storage box and lid configuration',
                choices=['none', 'basket', 'basket_lid']),
        declare('front_storage_box_divider',
                'Fit the removable divider in the front storage box',
                choices=booleans),

        # URDF/profile inputs
        declare('description_file', 'Absolute path to the robot xacro entry file.'),
        declare('xarm_kinematics_file', 'Path to xArm kinematics YAML'),
        declare('xarm_dynamics_file',
                'Auto-select dynamics for controlled or parked joints, or supply a YAML file'),

        # Runtime actions
        declare('use_rviz', 'Open the robot and sensor view in RViz', choices=booleans),
        declare('inertial_profile', 'URDF masses and inertias.', choices=['lightweight', 'physical']),
        declare('manipulator_inertial_profile', 'Arm, gripper and wrist payload inertials only',
                choices=['inherit', 'physical', 'lightweight']),
        declare('use_center_of_mass', 'Publish saved COM estimates.', choices=booleans),
        declare('center_of_mass_mode', 'Saved COM mass model (auto follows inertial_profile).',
                choices=['auto', 'nominal', 'physical', 'both']),
        declare('center_of_mass_config',
                'auto selects by accessory and mode; otherwise package:// or filesystem path (single mode).'),
        declare('initial_pose',
                'Optional arm trajectory after Gazebo spawns the robot.',
                choices=['none', 'home', 'slam']),

        # Command arbitration / teleop
        declare('use_twist_mux', 'Run the shared twist_mux command arbiter.', choices=booleans),
        declare('twist_mux_config', 'Shared simulation twist_mux policy YAML.'),

        declare('odom_mode',
                'Select the sole local odometry owner. ground_truth bridges Gazebo odometry and TF; ekf runs '
                'robot_localization from wheel odometry and chassis IMU.',
                choices=['ground_truth', 'ekf']),
        declare('local_ekf_config', 'Gazebo robot_localization EKF YAML.'),

        declare('controllers_config', 'Path to ros2_control controller YAML'),
        declare('local_odom_topic', 'Local odometry output topic for GT and EKF modes.'),
    ]

    world = LaunchConfiguration('world')
    render_engine = LaunchConfiguration('render_engine')
    use_sim_time = LaunchConfiguration('use_sim_time')
    description_file = PlatformFile('description_file', quote_for_command=True)
    namespace = LaunchConfiguration('namespace')
    gazebo_namespace = LaunchConfiguration('gazebo_namespace')
    robot_model = PathJoinSubstitution([gazebo_namespace, 'robot'])
    robot_namespace = PathJoinSubstitution(['/', gazebo_namespace])
    x, y, z = LaunchConfiguration('x'), LaunchConfiguration('y'), LaunchConfiguration('z')
    yaw = LaunchConfiguration('yaw')
    use_rviz = LaunchConfiguration('use_rviz')
    initialize_gripper = LaunchConfiguration('initialize_gripper')
    initial_pose = LaunchConfiguration('initial_pose')
    use_control = LaunchConfiguration('use_control')
    use_manipulator_control = LaunchConfiguration('use_manipulator_control')
    arm_enabled = AndSubstitution(use_control, use_manipulator_control)
    arm_control = IfCondition(arm_enabled)
    auto_joint_states = EqualsSubstitution(LaunchConfiguration('arm_joint_state_source'), 'auto')
    local_odom_topic = LaunchConfiguration('local_odom_topic')
    use_imu = LaunchConfiguration('use_imu')
    use_hokuyo = LaunchConfiguration('use_hokuyo')
    use_ouster = LaunchConfiguration('use_ouster')
    use_ouster_imu = LaunchConfiguration('use_ouster_imu')
    use_robot_envelope = LaunchConfiguration('use_robot_envelope')
    robot_envelope_config = LaunchConfiguration('robot_envelope_config')
    use_wrist_camera = LaunchConfiguration('use_wrist_camera')
    use_basket_camera = LaunchConfiguration('use_basket_camera')
    use_wheel_contacts = LaunchConfiguration('use_wheel_contacts')
    top_accessory = LaunchConfiguration('top_accessory')
    front_storage_box_divider = LaunchConfiguration('front_storage_box_divider')
    basket_camera_enabled = AndSubstitution(use_basket_camera, NotEqualsSubstitution(top_accessory, 'none'))
    rendering_cameras = OrSubstitution(use_wrist_camera, basket_camera_enabled)

    use_twist_mux = LaunchConfiguration('use_twist_mux')
    twist_mux_config = LaunchConfiguration('twist_mux_config')

    odom_mode = LaunchConfiguration('odom_mode')
    local_ekf_config = LaunchConfiguration('local_ekf_config')
    ground_truth_odom_condition = IfCondition(EqualsSubstitution(odom_mode, 'ground_truth'))
    ekf_odom_condition = IfCondition(EqualsSubstitution(odom_mode, 'ekf'))
    ouster_imu_condition = IfCondition(AndSubstitution(use_ouster, use_ouster_imu))

    xarm_kinematics_file = PlatformFile('xarm_kinematics_file', quote_for_command=True)
    xarm_dynamics_file = PlatformFile('xarm_dynamics_file', quote_for_command=True)
    controllers_config = PlatformFile('controllers_config', quote_for_command=True)

    # Retain the legacy TF-only publisher only for use_control=false with
    # use_manipulator_control=true. Physical freeze needs no synthetic states.
    frozen_manipulator_state = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            pkg_hsky_description, 'launch', 'frozen_manipulator_state.launch.py')),
        condition=IfCondition(AndSubstitution(AndSubstitution(NotSubstitution(use_control),
                                                            use_manipulator_control), auto_joint_states)),
        launch_arguments={
            'namespace': namespace,
            'use_sim_time': use_sim_time,
            'config_file': os.path.join(pkg_hsky_description, 'config', 'manipulator', 'frozen_sim_initial.yaml'),
            'joint_states_topic': 'platform/joint_states',
        }.items(),
    )

    def after_gazebo_exit(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            raise RuntimeError(f'Gazebo Fortress exited (exit {event.returncode})')
        return [EmitEvent(event=Shutdown(reason='Gazebo Fortress exited'))]

    def start_gazebo(context):
        # Supervise the simulator itself. With a shell parent the launch can
        # finish its shutdown while the simulator survives in the partition.
        selected_world = resolve_world_alias(world.perform(context), 'gazebo')
        if selected_world.startswith('package:'):
            selected_world = resolve_platform_file(selected_world, 'world')
        command = [FindExecutable(name='ign'), 'gazebo', selected_world]
        if IfCondition(LaunchConfiguration('auto_start')).evaluate(context):
            command.append('-r')
        if IfCondition(LaunchConfiguration('headless')).evaluate(context):
            command.append('-s')
            if render_engine.perform(context) == 'ogre2':
                command.append('--headless-rendering')
        command += ['-v', '4', '--render-engine', render_engine,
                    '--gui-config', gui_config, '--force-version', '6']

        world_share = research_world_share()
        shared_paths = ([str(world_share / 'gazebo/worlds'), str(world_share / 'gazebo/models')]
                        if world_share is not None else [])
        resource_paths = os.pathsep.join([
            os.path.join(pkg_hsky_gazebo, 'worlds'),
            *shared_paths,
            *(os.path.join(prefix, 'share') for prefix in
              context.environment.get('AMENT_PREFIX_PATH', '').split(os.pathsep) if prefix),
        ])
        gazebo_env: dict[SomeSubstitutionsType, SomeSubstitutionsType] = {
            name: [resource_paths, os.pathsep, EnvironmentVariable(name, default_value='')]
            for name in ('GZ_SIM_RESOURCE_PATH', 'IGN_GAZEBO_RESOURCE_PATH')
        }
        gazebo_env.update({
            name: [EnvironmentVariable(name, default_value=''), os.pathsep,
                   EnvironmentVariable('LD_LIBRARY_PATH', default_value='')]
            for name in ('GZ_SIM_SYSTEM_PLUGIN_PATH', 'IGN_GAZEBO_SYSTEM_PLUGIN_PATH')
        })
        if arm_control.evaluate(context):
            # The Fortress control plugin destroys its executor after unloading
            # the gripper controller. Its ROS callbacks still need this library.
            gazebo_env['LD_PRELOAD'] = [EnvironmentVariable('LD_PRELOAD', default_value=''),
                                        ' libgripper_action_controller.so']
        return [ExecuteProcess(
            cmd=command, name='ign gazebo', output='screen', additional_env=gazebo_env,
            on_exit=after_gazebo_exit,
        )]

    clock_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge', output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
    )

    # Expand once before RSP and the Filtering include consume the same XML.
    platform_model = LaunchConfiguration('platform_robot_description')
    robot_description_content = Command([
        FindExecutable(name='xacro'), ' ', description_file,
        ' backend:=gazebo',
        ' use_control:=', use_control,
        ' use_manipulator:=', LaunchConfiguration('use_manipulator'),
        ' use_manipulator_control:=', use_manipulator_control,
        ' use_imu:=', use_imu,
        ' use_hokuyo:=', use_hokuyo,
        ' use_ouster:=', use_ouster,
        ' use_ouster_imu:=', use_ouster_imu,
        ' use_wrist_camera:=', use_wrist_camera,
        ' use_basket_camera:=', use_basket_camera,
        ' use_wheel_contacts:=', use_wheel_contacts,
        ' use_wheel_slip:=', LaunchConfiguration('use_wheel_slip'),
        ' top_accessory:=', top_accessory,
        ' front_storage_box_divider:=', front_storage_box_divider,
        ' inertial_profile:=', LaunchConfiguration('inertial_profile'),
        ' manipulator_inertial_profile:=', LaunchConfiguration('manipulator_inertial_profile'),
        ' namespace:=', robot_namespace,
        ' xarm_kinematics_file:=', xarm_kinematics_file,
        ' xarm_dynamics_file:=', xarm_dynamics_file,
        ' controllers_config:=', controllers_config,
    ])

    gripper_states_for_tf = Node(
        package='hsky_gazebo', executable='gripper_joint_states_for_tf', namespace=namespace,
        condition=arm_control,
        parameters=[{'robot_description': ParameterValue(platform_model, value_type=str),
                     'use_sim_time': use_sim_time}],
    )
    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        namespace=namespace,
        output="screen",
        parameters=[
            {"robot_description": ParameterValue(platform_model, value_type=str)},
            {"use_sim_time": use_sim_time},
            # The SIM controller runs at up to 150 Hz. Dropping its intermediate
            # poses can move a grazing Ouster beam across a wrist mesh edge.
            {"publish_frequency": ParameterValue(IfElseSubstitution(
                arm_enabled, if_value='150.0', else_value='20.0'), value_type=float)},
        ],
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
            ('joint_states', IfElseSubstitution(
                arm_enabled, if_value='platform/rsp_joint_states',
                else_value='platform/joint_states')),
        ],
    )

    # The model's Gazebo plugin creates the Controller Manager.
    spawn_robot_node = Node(
        package='ros_gz_sim',
        executable='create',
        namespace=namespace,
        arguments=[
            '-name', robot_model,
            '-x', x, '-y', y, '-z', z, '-Y', yaw,
            '-topic', robot_namespace / 'robot_description',
        ],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # Gazebo GUI -> ROS Twist. ros2_control consumes chassis commands directly in ROS.
    node_gui_cmd_vel_desired_bridge = Node(
        name='gui_cmd_vel_desired_bridge',
        executable='parameter_bridge',
        package='ros_gz_bridge',
        namespace=namespace,
        output='screen',
        arguments=[
            ['/cmd_vel_desired@geometry_msgs/msg/Twist[ignition.msgs.Twist'],
        ],
        remappings=[
            ('/cmd_vel_desired', 'gazebo_teleop/cmd_vel'),
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # Gazebo owns odom -> base_forward_link only in ground_truth mode. In EKF mode
    # robot_localization is the only publisher of this transform.
    node_odom_base_tf_bridge = Node(
        name='odom_base_tf_bridge',
        executable='parameter_bridge',
        package='ros_gz_bridge',
        namespace=namespace,
        output='screen',
        arguments=[
            ['/model/', robot_model, '/tf@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V'],
        ],
        remappings=[
            (['/model/', robot_model, '/tf'], 'tf'),
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=ground_truth_odom_condition,
    )

    node_perfect_odom_bridge = Node(
        name='perfect_odom_bridge',
        executable='parameter_bridge',
        package='ros_gz_bridge',
        namespace=namespace,
        output='screen',
        arguments=[
            [robot_namespace / 'platform/perfect_odom', '@nav_msgs/msg/Odometry[ignition.msgs.Odometry'],
        ],
        remappings=[
            (robot_namespace / 'platform/perfect_odom', local_odom_topic),
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=ground_truth_odom_condition,
    )

    node_wheel_contacts_bridge = Node(
        name='wheel_contacts_bridge',
        executable='parameter_bridge',
        package='ros_gz_bridge',
        output='screen',
        condition=IfCondition(use_wheel_contacts),
        arguments=[[robot_namespace / f'sensors/contact/{wheel}_wheel_link',
                    '@ros_gz_interfaces/msg/Contacts[ignition.msgs.Contacts']
                   for wheel in ('front_left', 'front_right', 'rear_left', 'rear_right')],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # Ouster's IMU has its own switch; MOLA consumes this raw IMU stream.
    sensor_bridges = []
    for sensor, enabled in (
        ('imu', IfCondition(use_imu)),
        ('hokuyo', IfCondition(use_hokuyo)),
        ('ouster', IfCondition(use_ouster)),
        ('ouster_imu', ouster_imu_condition),
    ):
        sensor_bridges.append(Node(
            package='ros_gz_bridge', executable='parameter_bridge', name=f'{sensor}_gz_bridge',
            namespace=robot_namespace / 'sensors', output='screen', condition=enabled,
            parameters=[
                {'use_sim_time': use_sim_time},
                {'config_file': os.path.join(pkg_hsky_gazebo, 'config', 'sensors', sensor + '.yaml')},
                {'expand_gz_topic_names': True},
            ],
        ))

    # One shared sensor-processing pipeline owns masking, fusion and cleanup.
    sensor_processing = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            pkg_hsky_self_filtering_ros, 'launch', 'lidar_filtering.launch.py')),
        launch_arguments={
            'mode': 'sim',
            'namespace': namespace,
            'use_sim_time': use_sim_time,
            **{name: LaunchConfiguration(name) for name in LIDAR_ARGUMENTS},
            'robot_description': platform_model,
        }.items(),
    )

    #   platform/odom + sensors/imu/data -> robot_localization EKF
    #                                  -> localization/odometry
    #                                  -> odom -> base_forward_link TF
    #
    # EKF and ground-truth modes are mutually exclusive so there is exactly one
    # publisher for odom -> base_forward_link and for the canonical odometry topic.
    local_ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_local_odom',
        namespace=namespace,
        output='screen',
        condition=ekf_odom_condition,
        parameters=[local_ekf_config, {'use_sim_time': use_sim_time}],
        remappings=[
            ('odometry/filtered', local_odom_topic),
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
        ],
    )

    def camera_bridges(camera, enabled):
        camera_topic = robot_namespace / camera
        bridges = [Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            name=f'{camera}_gz_bridge', namespace=namespace, output='screen',
            condition=enabled,
            parameters=[{'use_sim_time': use_sim_time, 'expand_gz_topic_names': True,
                         'config_file': os.path.join(pkg_hsky_gazebo, 'config', 'sensors', camera + '.yaml')}],
        )]
        for source, channel, bridge in [('image', 'color', 'image'), ('depth_image', 'depth', 'depth')]:
            remappings = [(camera_topic / source, camera_topic / channel / 'image')]
            for transport in ('compressed', 'compressedDepth', 'theora'):
                remappings.append((camera_topic / source / transport, camera_topic / channel / transport))
            bridges.append(Node(
                package='ros_gz_image', executable='image_bridge',
                name=f'{camera}_gz_{bridge}_bridge', namespace=namespace, output='screen',
                condition=enabled, parameters=[{'use_sim_time': use_sim_time}],
                arguments=[camera_topic / source], remappings=remappings,
            ))
        return bridges

    center_of_mass = GroupAction(
        condition=IfCondition(LaunchConfiguration('use_center_of_mass')),
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                pkg_hsky_description, 'launch', 'center_of_mass.launch.py')),
            launch_arguments={
                'namespace': namespace,
                'use_sim_time': use_sim_time,
                'top_accessory': top_accessory,
                'inertial_profile': LaunchConfiguration('inertial_profile'),
                'center_of_mass_mode': LaunchConfiguration('center_of_mass_mode'),
                'center_of_mass_config': LaunchConfiguration('center_of_mass_config'),
            }.items(),
        )],
    )

    # Controllers, initial poses and RViz
    def register_control_startup(context):
        # Resolve the selected robot here. The parent launch may have left its scope
        # by the time the Gazebo create process exits.
        robot_ns = robot_namespace.perform(context)
        sim_clock = IfCondition(use_sim_time).evaluate(context)
        with_arm = arm_control.evaluate(context)

        after_spawn = []
        if IfCondition(use_control).evaluate(context):
            render = IfCondition(rendering_cameras).evaluate(context)
            names = ['joint_state_broadcaster', 'platform_velocity_controller']
            if with_arm:
                names += ['arm_traj_controller', 'gripper_controller']
            for controller in names:
                after_spawn.append(Node(
                    package='controller_manager', executable='spawner', namespace=robot_ns,
                    arguments=['--controller-manager-timeout', '120', controller,
                               '--switch-timeout', '30' if render else '5',
                               '--service-call-timeout', '40' if render else '10'],
                    parameters=[{'use_sim_time': sim_clock}],
                    additional_env={'ROS_SUPER_CLIENT': 'True'}, output='screen',
                ))
        if IfCondition(use_twist_mux).evaluate(context):
            after_spawn.append(Node(
                package='twist_mux', executable='twist_mux', name='twist_mux', namespace=robot_ns,
                parameters=[twist_mux_config.perform(context), {'use_sim_time': sim_clock}],
                remappings=[('cmd_vel_out', 'platform/cmd_vel_unstamped'),
                            ('/diagnostics', 'diagnostics'), ('/tf', 'tf'), ('/tf_static', 'tf_static')],
                output='screen',
            ))

        gripper_init = None
        initializers = []
        if with_arm:
            if IfCondition(initialize_gripper).evaluate(context):
                gripper_params: dict[str, str | float] = {
                    'action_topic': os.path.join(robot_ns, 'gripper_controller/gripper_cmd'),
                }
                if IfCondition(use_wrist_camera).evaluate(context):
                    gripper_params['position'] = 0.30  # Clear the wrist camera bracket.
                gripper_init = Node(
                    package='hsky_gazebo', executable='gripper_init', name='gripper_init_node',
                    namespace=robot_ns, parameters=[gripper_params], output='screen',
                )
                initializers.append(gripper_init)
            pose = initial_pose.perform(context)
            if pose != 'none':
                initializers.append(Node(
                    package='hsky_gazebo', executable='manipulator_initial_pose', namespace=robot_ns,
                    parameters=[{'initial_pose': pose}], output='screen',
                ))

        at_launch = []
        if IfCondition(use_rviz).evaluate(context):
            view = Path(pkg_hsky_gazebo) / 'rviz/robot.rviz'
            viewer = Node(
                package='rviz2', executable='rviz2', name='rviz2', namespace=robot_ns, output='screen',
                arguments=['-d', str(view)],
                parameters=[{
                    'use_sim_time': sim_clock, 'namespace': robot_ns, 'config': str(view),
                }],
                remappings=[
                    ('joint_states', 'platform/joint_states'),
                    ('dynamic_joint_states', 'platform/dynamic_joint_states'),
                    ('platform_velocity_controller/odom', 'platform/odom'),
                    ('platform_velocity_controller/cmd_vel_unstamped', 'platform/cmd_vel_unstamped'),
                    ('platform_velocity_controller/reference', 'platform/cmd_vel_unstamped'),
                    ('/diagnostics', 'diagnostics'), ('/tf', 'tf'), ('/tf_static', 'tf_static'),
                    ('~/robot_description', 'robot_description'),
                ],
            )
            if gripper_init is None:
                at_launch.append(viewer)
            else:
                after_spawn.append(RegisterEventHandler(OnProcessExit(target_action=gripper_init, on_exit=[viewer])))

        if initializers:
            after_spawn.append(TimerAction(period=5.0, actions=initializers))
        spawn_handler = RegisterEventHandler(OnProcessExit(
            target_action=spawn_robot_node, on_exit=partial(_after_robot_spawn, actions=after_spawn)))
        return [spawn_handler, *at_launch]

    return LaunchDescription([
        *arguments,
        # Resolve the selected inputs before starting any Gazebo processes.
        OpaqueFunction(function=_prepare_platform_inputs, args=[arm_control]),
        OpaqueFunction(function=_expand_platform_description, args=[robot_description_content]),
        SetLaunchConfiguration('twist_mux_config', PlatformFile('twist_mux_config'),
                               condition=IfCondition(use_twist_mux)),
        SetLaunchConfiguration('local_ekf_config', PlatformFile('local_ekf_config'), condition=ekf_odom_condition),
        GroupAction(actions=[sensor_processing]),
        local_ekf,

        clock_bridge,
        OpaqueFunction(function=start_gazebo),
        gripper_states_for_tf,
        rsp_node,
        frozen_manipulator_state,
        # Register the exit handler before the create process can finish.
        OpaqueFunction(function=register_control_startup),
        spawn_robot_node,

        node_gui_cmd_vel_desired_bridge,
        node_odom_base_tf_bridge,
        node_perfect_odom_bridge,
        GroupAction(actions=[
            node_wheel_contacts_bridge,
            *sensor_bridges,
            *camera_bridges('wrist_camera', IfCondition(use_wrist_camera)),
            *camera_bridges('basket_camera', IfCondition(basket_camera_enabled)),
        ]),
        LogInfo(msg=[
            '[hsky_gazebo] local odometry mode: ', odom_mode,
            ' | canonical odom: ', robot_namespace / local_odom_topic,
        ]),
        LogInfo(
            condition=ouster_imu_condition,
            msg=['[hsky_gazebo] Ouster IMU enabled: ', robot_namespace / 'sensors/ouster/imu',
                 ' (raw, intended for MOLA)'],
        ),
        LogInfo(
            condition=IfCondition(use_robot_envelope),
            msg=['[hsky_gazebo] Robot envelope enabled using: ', robot_envelope_config],
        ),
        LogInfo(
            condition=ground_truth_odom_condition,
            msg='[hsky_gazebo] Gazebo ground truth owns odom -> base_forward_link',
        ),
        center_of_mass,
    ])
