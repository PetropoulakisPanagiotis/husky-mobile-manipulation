"""Launch the synchronous on-demand Husky VLM DescribeImage service."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            "image_topic",
            default_value="/husky/basket_camera/color/image",
            description="Raw sensor_msgs/msg/Image topic",
        ),
        DeclareLaunchArgument(
            "result_topic", default_value="/hsky_vlm_camera/result",
            description="Successful inference result stream for ROS subscribers",
        ),
        DeclareLaunchArgument(
            "capture_timeout_seconds",
            default_value="5.0",
            description="Seconds to wait for a post-request camera frame",
        ),
        DeclareLaunchArgument(
            "cpu_threads",
            default_value="4",
            description="PyTorch CPU thread count",
        ),
        DeclareLaunchArgument(
            "max_new_tokens",
            default_value="128",
            description="Maximum generated response tokens",
        ),
        DeclareLaunchArgument(
            "start_question_handler", default_value="false",
            description="Start ROS topic question handler",
        ),
        DeclareLaunchArgument(
            "question_topic", default_value="/husky/vlm_question",
            description="ROS std_msgs/String topic carrying VLM questions",
        ),
        Node(
            package="hsky_vlm_engine",
            executable="camera_node",
            name="hsky_vlm_camera",
            output="screen",
            parameters=[{
                "image_topic": LaunchConfiguration("image_topic"),
                "result_topic": LaunchConfiguration("result_topic"),
                "capture_timeout_seconds": ParameterValue(
                    LaunchConfiguration("capture_timeout_seconds"), value_type=float
                ),
                "cpu_threads": ParameterValue(
                    LaunchConfiguration("cpu_threads"), value_type=int
                ),
                "max_new_tokens": ParameterValue(
                    LaunchConfiguration("max_new_tokens"), value_type=int
                ),
            }],
        ),
        Node(
            package="hsky_vlm_engine",
            executable="question_handler",
            name="hsky_vlm_question_handler",
            output="screen",
            condition=IfCondition(LaunchConfiguration("start_question_handler")),
            parameters=[{
                "question_topic": LaunchConfiguration("question_topic"),
            }],
        ),
    ])
