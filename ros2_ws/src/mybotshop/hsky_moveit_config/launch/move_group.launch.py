from pathlib import Path
from shlex import quote

from ament_index_python.packages import get_package_share_directory
from hsky_common.launch_inputs import rviz_config
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, EnvironmentVariable, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.utilities import make_namespace_absolute, prefix_namespace


def generate_launch_description():
    package_share = Path(get_package_share_directory("hsky_moveit_config"))
    config = package_share / "config"
    namespace = LaunchConfiguration("namespace")
    # The RDF loader reads the exact URDF published by the running platform.
    parameters = {
        "robot_description_semantic": ParameterValue(Command([
            FindExecutable(name="xacro"), " ", quote(str(config / "hsky.srdf.xacro")),
            " use_wrist_camera:=", LaunchConfiguration("use_wrist_camera"),
            " top_accessory:=", LaunchConfiguration("top_accessory"),
        ]), value_type=str),
        "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
    }
    remappings = [("joint_states", "platform/joint_states"), ("/tf", "tf"), ("/tf_static", "tf_static")]

    def start_rviz(context):
        parent_ns = context.launch_configurations.get("ros_namespace")
        robot_ns = make_namespace_absolute(prefix_namespace(parent_ns, namespace.perform(context)) or "/")
        view = rviz_config(context, package_share / "rviz/robot.rviz", robot_ns)
        return [Node(
            package="rviz2", executable="rviz2", name="rviz2", namespace=robot_ns, output="screen",
            arguments=["-d", str(view)], parameters=[str(config / "move_group.yaml"), parameters],
            remappings=remappings,
        )]

    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="husky"),
        DeclareLaunchArgument("use_sim_time", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("use_rviz", default_value="false", choices=["true", "false"],
                              description="Open RViz with the MoveIt planning scene"),
        DeclareLaunchArgument("use_wrist_camera", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("top_accessory", default_value="none", choices=["none", "basket", "basket_lid"]),
        Node(
            package="hsky_moveit_config", executable="pick_task_owner",
            namespace=namespace, output="screen",
        ),
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            # The Humble trajectory manager's ROS callback group can outlive
            # its controller plugin. Keep its deleter mapped until Node teardown.
            additional_env={"LD_PRELOAD": [
                EnvironmentVariable("LD_PRELOAD", default_value=""),
                " libmoveit_simple_controller_manager.so",
            ]},
            namespace=namespace,
            output="screen",
            parameters=[str(config / "move_group.yaml"), parameters],
            remappings=remappings,
        ),
        OpaqueFunction(function=start_rviz, condition=IfCondition(LaunchConfiguration("use_rviz"))),
    ])
