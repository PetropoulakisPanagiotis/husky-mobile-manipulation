"""Start the tabletop experiment with a stationary Husky in Gazebo Fortress."""

from pathlib import Path

from hsky_common.launch_inputs import relative_robot_namespace
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def start_tabletop_experiment(context, public_arguments):
    # Humble wraps the CLI entry file in an IncludeLaunchDescription. Its argv
    # belongs to that file; a parent experiment may declare additional options.
    launch_options = {'launch-prefix', 'launch-prefix-filter'}
    root = getattr(context.get_locals_as_dict().get('event'), 'launch_description', None)
    if root and any(isinstance(action, IncludeLaunchDescription) and
                    Path(action.launch_description_source.location).resolve() == Path(__file__).resolve()
                    for action in root.entities):
        requested = {arg.split(':=', 1)[0] for arg in context.argv if ':=' in arg}
        unsupported = requested.difference(public_arguments, launch_options)
        if unsupported:
            raise RuntimeError(f"Unsupported tabletop demo argument(s): {', '.join(sorted(unsupported))}. "
                               f"Available arguments: {', '.join(public_arguments)}.")

    # GroupAction preserves the launch environment and restores the parent's
    # settings on exit. Only ROS launch context and the public demo arguments
    # are inputs. Ignore unrelated platform settings from a parent launch.
    inherited = launch_options | {'ros_namespace', 'ros_remaps', 'global_params'}
    unrelated_arguments = context.launch_configurations.keys() - set(public_arguments) - inherited
    for key in unrelated_arguments:
        del context.launch_configurations[key]

    namespace = relative_robot_namespace(context.launch_configurations['namespace'])
    gazebo = FindPackageShare('hsky_gazebo')
    # The controllers and MoveIt share a robot model, namespace and Gazebo clock.
    model = {
        'namespace': namespace,
        'top_accessory': context.launch_configurations['top_accessory'],
        'use_wrist_camera': context.launch_configurations['use_wrist_camera'],
        'use_sim_time': 'true',
    }
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([gazebo, 'launch', 'fortress_united.launch.py'])
        ),
        launch_arguments={
            **model,
            'front_storage_box_divider': context.launch_configurations['front_storage_box_divider'],
            'world': PathJoinSubstitution([gazebo, 'worlds', 'pick_place.sdf']),
            'headless': context.launch_configurations['headless'],
            'render_engine': context.launch_configurations['render_engine'],
            'x': '0', 'y': '0', 'z': '0.14', 'yaw': '0',
            'use_control': 'true',
            'use_manipulator_control': 'true',
            'manipulator_inertial_profile': 'physical',
            'initialize_gripper': 'false',
            'xarm_dynamics_file': 'package://hsky_description/urdf/config/xarm6/dynamics/default.yaml',
            'use_rviz': 'false',
            'use_twist_mux': 'false',
            'use_imu': 'false',
            'use_hokuyo': 'false',
            'use_ouster': 'false',
            'use_ouster_imu': 'false',
            'use_hokuyo_self_filter': 'false',
            'use_ouster_self_filter': 'false',
            'use_lidar_fusion': 'false',
            'use_robot_envelope': 'false',
            'use_basket_camera': context.launch_configurations['use_basket_camera'],
            'odom_mode': 'ground_truth',
        }.items(),
    )
    motion_planner = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('hsky_moveit_config'), 'launch', 'move_group.launch.py',
        ])),
        launch_arguments={**model, 'use_rviz': context.launch_configurations['use_rviz']}.items(),
    )
    grasp_bridge = Node(package='hsky_gazebo', executable='attacher', namespace=namespace,
                        parameters=[{'use_sim_time': True}], output='screen')
    return [simulation, motion_planner, grasp_bridge]


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('namespace', default_value='husky',
                              description='Robot namespace for the controllers, MoveIt and gripper'),
        DeclareLaunchArgument('use_rviz', default_value='false', choices=['true', 'false'],
                              description='Open the dedicated MoveIt planning view in RViz'),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false'],
                              description='Run the tabletop simulation without the Gazebo window'),
        DeclareLaunchArgument('render_engine', default_value='ogre2', choices=['ogre2', 'ogre'],
                              description='Gazebo renderer; use ogre for older GL implementations'),
        DeclareLaunchArgument('top_accessory', default_value='none',
                              choices=['none', 'basket', 'basket_lid'],
                              description='Select the front storage box and lid configuration'),
        DeclareLaunchArgument('front_storage_box_divider', default_value='true', choices=['true', 'false'],
                              description='Install the front storage box divider'),
        DeclareLaunchArgument('use_wrist_camera', default_value='false', choices=['true', 'false'],
                              description='Enable the simulated wrist camera'),
        DeclareLaunchArgument('use_basket_camera', default_value='false', choices=['true', 'false'],
                              description='Enable camera streams on a mounted basket'),
    ]
    return LaunchDescription([GroupAction(actions=[
        *arguments,
        OpaqueFunction(function=start_tabletop_experiment, args=([arg.name for arg in arguments],)),
    ])])
