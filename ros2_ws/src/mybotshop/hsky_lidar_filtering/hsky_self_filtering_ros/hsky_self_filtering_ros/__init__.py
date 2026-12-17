"""Launch contracts for the HSKY LiDAR filters."""

# The Gazebo launch forwards these arguments to lidar_filtering.launch.py.
LIDAR_ARGUMENTS = (
    'use_ouster', 'use_hokuyo', 'use_ouster_self_filter', 'use_hokuyo_self_filter',
    'use_lidar_fusion', 'use_robot_envelope', 'ouster_self_filter_config', 'hokuyo_self_filter_config',
    'lidar_fusion_config', 'post_fusion_cleanup_config', 'obstacle_cloud_topic', 'robot_envelope_config',
)
