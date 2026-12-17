#!/usr/bin/env python3

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap


AUTO = "__config__"


# Friendly YAML keys under `mola_pipeline:` mapped to the environment variables
# consumed by MOLA-LO's pipeline YAML. Values set to null/"" are intentionally
# not exported, so the selected upstream pipeline keeps its own default/heuristic.
#
# Keep launch-level settings (topics, frames, QoS, IMU gravity correction, map
# loading, etc.) under `mola:`. This table is for knobs that are *not* regular
# arguments of ros2-lidar-odometry.launch.py.
MOLA_PIPELINE_ENV_MAP = {
    # Sensor/range handling:
    "lidar_name": "MOLA_LIDAR_NAME",
    "lidar_count": "MOLA_LIDAR_COUNT",
    "lidar_max_time_offset_s": "MOLA_LIDAR_MAX_TIME_OFFSET",
    "absolute_minimum_observation_radius_m": "MOLA_ABS_MIN_SENSOR_RANGE",
    "minimum_range_filter_m": "MOLA_MINIMUM_RANGE_FILTER",
    "maximum_range_filter_m": "MOLA_MAXIMUM_RANGE_FILTER",
    "imu_name": "MOLA_IMU_NAME",

    # IMU gravity prior details:
    "imu_gravity_rank2": "MOLA_IMU_GRAVITY_RANK2",
    "imu_gravity_adaptive_sigma": "MOLA_IMU_GRAVITY_ADAPTIVE_SIGMA",

    "deskew_ignore_accelerometer": "MOLA_DESKEW_IGNORE_ACCELEROMETER",
    "ignore_no_point_stamps": "MOLA_IGNORE_NO_POINT_STAMPS",
    "scan_point_stamps_adjust_method": "MOLA_SCAN_POINT_STAMPS_ADJUST_METHOD",
    "publish_deskewed_scans": "MOLA_LO_PUBLISH_DESKEWED_SCANS",

    # Mapping/local-map update:
    "save_metric_map_file": "MOLA_SAVE_MM",
    "load_map_after_gui_init": "MOLA_LO_LOAD_MAP_AFTER_GUI",
    "minimum_icp_quality": "MOLA_MINIMUM_ICP_QUALITY",
    "min_translation_between_map_updates_m": "MOLA_MIN_XYZ_BETWEEN_MAP_UPDATES",
    "min_rotation_between_map_updates_deg": "MOLA_MIN_ROT_BETWEEN_MAP_UPDATES",
    "local_map_max_size_m": "MOLA_LOCAL_MAP_MAX_SIZE",
    "publish_local_map_updates_every_n": "MOLA_PUBLISH_LOCAL_MAP_UPDATES_EVERY_N",

    # Adaptive ICP correspondence threshold:
    "sigma_initial_m": "MOLA_SIGMA_INITIAL",
    "sigma_min_motion_m": "MOLA_SIGMA_MIN_MOTION",
    "sigma_max_motion_m": "MOLA_SIGMA_MAX_MOTION",
    "sigma_max_step_m": "MOLA_SIGMA_MAX_STEP",
    "sigma_quality_setpoint": "MOLA_SIGMA_CONTROLLER_QUALITY_SETPOINT",
    "sigma_controller_gain": "MOLA_SIGMA_CONTROLLER_GAIN",
    "adaptive_threshold_alpha": "MOLA_ADAPT_THRESHOLD_ALPHA",
    "adaptive_threshold_recover": "MOLA_ADAPT_THRESHOLD_RECOVER",
    "adaptive_threshold_recover_after_n_bad": "MOLA_ADAPT_THRESHOLD_RECOVER_AFTER_N_BAD",
    "adaptive_threshold_recover_growth_factor": "MOLA_ADAPT_THRESHOLD_RECOVER_GROWTH_FACTOR",

    # Observation filtering / cloud density:
    "observation_prefilter_file": "MOLA_LO_OBS_PREFILTER_PIPELINE_FILE",
    # NOTE: in the current GICP pipeline this single override is used by BOTH
    # adaptive decimators. Leave null to retain their different defaults
    # (map=0.15 m, ICP=0.10 m).
    "cloud_decimation_voxel_size_m": "MOLA_CLOUD_DECIMATION_VOXEL_SIZE",
    "decimated_points_map": "MOLA_DECIMATED_POINTS_MAP",
    "decimated_points_icp": "MOLA_DECIMATED_POINTS_ICP",

    # ICP optimizer / covariance:
    "max_icp_iterations": "MOLA_MAX_ICP_ITERATIONS",
    "localmap_layer_name": "MOLA_LOCALMAP_LAYER_NAME",
    "localmap_class": "MOLA_LOCALMAP_CLASS",
    "robust_kernel": "MOLA_LO_ROBUST_KERNEL",
    "robust_kernel_param": "MOLA_LO_ROBUST_KERNEL_PARAM",
    "robust_kernel_prior_ref_blend": "MOLA_LO_ROBUST_KERNEL_PRIOR_REF_BLEND",
    "icp_covariance_method": "MOLA_ICP_COVARIANCE_METHOD",
    "icp_cov_default_point_sigma_m": "MOLA_ICP_COV_DEFAULT_POINT_SIGMA",
    "icp_cov_floor_xyz_m": "MOLA_ICP_COV_FLOOR_XYZ",
    "icp_cov_floor_angles_deg": "MOLA_ICP_COV_FLOOR_ANGLES_DEG",

    # GICP KeyframePointCloudMap correspondence search:
    "localmap_max_search_keyframes": "MOLA_LOCALMAP_MAX_SEARCH_KEYFRAMES",
    "localmap_k_correspondences_for_cov": "MOLA_LOCALMAP_K_CORRESPONDENCES_FOR_COV",
    "localmap_min_correspondences_for_cov": "MOLA_LOCALMAP_MIN_CORRESPONDENCES_FOR_COV",
    "localmap_max_distance_for_cov_m": "MOLA_LOCALMAP_MAX_DISTANCE_FOR_COV",
    "localmap_use_view_direction_filter": "MOLA_LOCALMAP_USE_VIEW_DIRECTION_FILTER",
    "localmap_view_direction_filter_angle_deg": "MOLA_LOCALMAP_VIEW_DIRECTION_FILTER_ANGLE_DEG",
    "localmap_diverse_keyframes": "MOLA_LOCALMAP_DIVERSE_KEYFRAMES",
    "localmap_viz_max_points_per_kf": "MOLA_LOCALMAP_VIZ_MAX_POINTS_PER_KF",
    "localmap_viz_max_points_overall": "MOLA_LOCALMAP_VIZ_MAX_POINTS_OVERALL",

    # Simplemap / offline loop closure products:
    "simplemap_output": "MOLA_SIMPLEMAP_OUTPUT",
    "simplemap_min_translation_m": "MOLA_SIMPLEMAP_MIN_XYZ",
    "simplemap_min_rotation_deg": "MOLA_SIMPLEMAP_MIN_ROT",
    "simplemap_generate_lazy_load": "MOLA_SIMPLEMAP_GENERATE_LAZY_LOAD",
    "simplemap_also_non_keyframes": "MOLA_SIMPLEMAP_ALSO_NON_KEYFRAMES",
    "save_deskewed_scans": "MOLA_SAVE_DESKEWED_SCANS",

    # Trajectory/debug/profiling:
    "save_trajectory": "MOLA_SAVE_TRAJECTORY",
    "tum_trajectory_output": "MOLA_TUM_TRAJECTORY_OUTPUT",
    "profiler": "MOLA_PROFILER",
    "write_debug_icp_log_if_quality_under": "MOLA_WRITE_DEBUG_ICP_LOG_IF_QUALITY_UNDER",
    "generate_icp_debug_files": "MP2P_ICP_GENERATE_DEBUG_FILES",
    "icp_log_files_decimation": "MP2P_ICP_LOG_FILES_DECIMATION",
    "icp_log_save_details": "MP2P_ICP_LOG_FILES_SAVE_DETAILS",
    "icp_log_save_details_decimation": "MP2P_ICP_LOG_FILES_SAVE_DETAILS_DECIMATION",
    "save_debug_traces": "MOLA_SAVE_DEBUG_TRACES",
    "debug_traces_file": "MOLA_DEBUG_TRACES_FILE",

    # Initial localization / IMU calibration details not exposed as regular launch args:
    "initial_imu_window_s": "MOLA_LO_INITIAL_IMU_WINDOW",
    "initial_imu_min_samples": "MOLA_LO_INITIAL_IMU_MIN_SAMPLES",
    "initial_imu_max_dispersion_deg": "MOLA_LO_INITIAL_IMU_MAX_DISPERSION",
    "initial_imu_dispersion_timeout_s": "MOLA_LO_INITIAL_IMU_DISPERSION_TIMEOUT",
    "initial_imu_use_orientation": "MOLA_LO_INITIAL_IMU_USE_ORIENTATION",
    "init_state_estimator_max_position_sigma_m": "MOLA_LO_INIT_SE_MAX_POS_SIGMA",
    "init_state_estimator_max_orientation_sigma_deg": "MOLA_LO_INIT_SE_MAX_ORI_SIGMA",
    "init_state_estimator_timeout_s": "MOLA_LO_INIT_SE_TIMEOUT",

    # Motion model:
    "max_time_to_use_velocity_model_s": "MOLA_MAX_TIME_TO_USE_VELOCITY_MODEL",
}


def _env_value(value: Any) -> str:
    """Convert YAML scalar to an environment-variable string."""
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value)


def _pipeline_environment_actions(config: Dict[str, Any]):
    """Build scoped SetEnvironmentVariable actions from config mappings.

    `mola_pipeline:` provides friendly stable names. `mola_env:` is an advanced
    passthrough for upstream variables that are not in the friendly table yet.
    Raw entries are intentionally restricted to MOLA_* and MP2P_ICP_* names.
    """
    pipeline_cfg = config.get("mola_pipeline", {}) or {}
    raw_env_cfg = config.get("mola_env", {}) or {}

    if not isinstance(pipeline_cfg, dict):
        raise RuntimeError("Optional 'mola_pipeline:' entry must be a mapping")
    if not isinstance(raw_env_cfg, dict):
        raise RuntimeError("Optional 'mola_env:' entry must be a mapping")

    unknown = sorted(set(pipeline_cfg) - set(MOLA_PIPELINE_ENV_MAP))
    if unknown:
        raise RuntimeError(
            "Unknown mola_pipeline key(s): " + ", ".join(unknown) +
            ". Use mola_env: for an advanced raw MOLA_* override."
        )

    env_values = {}
    for key, value in pipeline_cfg.items():
        # null and empty string mean: do not override the upstream default.
        if value is None or value == "":
            continue
        env_values[MOLA_PIPELINE_ENV_MAP[key]] = _env_value(value)

    for name, value in raw_env_cfg.items():
        if not isinstance(name, str) or not (
            name.startswith("MOLA_") or name.startswith("MP2P_ICP_")
        ):
            raise RuntimeError(
                "mola_env keys must start with 'MOLA_' or 'MP2P_ICP_', "
                f"got: {name!r}"
            )
        if value is None or value == "":
            continue
        # Raw advanced values deliberately win over friendly aliases.
        env_values[name] = _env_value(value)

    return [
        SetEnvironmentVariable(name=name, value=value)
        for name, value in sorted(env_values.items())
    ], env_values


def _as_launch_string(value: Any) -> str:
    if isinstance(value, bool):
        return "True" if value else "False"
    if value is None:
        return ""
    return str(value)


def _as_bool(value: Any, key: str) -> bool:
    if isinstance(value, bool):
        return value

    normalized = str(value).strip().lower()
    if normalized == "true":
        return True
    if normalized == "false":
        return False

    raise RuntimeError(
        f"MOLA config key '{key}' must be true/false, got: {value!r}"
    )


def _load_yaml(path: str) -> Dict[str, Any]:
    """Load a complete MOLA config or a single overlay of a sibling/base YAML."""
    def read(config_path: Path) -> Dict[str, Any]:
        if not config_path.is_file():
            raise RuntimeError(f"Config file does not exist: {config_path}")
        with config_path.open("r", encoding="utf-8") as stream:
            data = yaml.safe_load(stream) or {}
        if not isinstance(data, dict):
            raise RuntimeError(f"MOLA config must be a mapping: {config_path}")
        for section in ("mola", "mola_pipeline", "mola_env"):
            if section in data and data[section] is not None and not isinstance(data[section], dict):
                raise RuntimeError(f"'{section}:' must be a mapping: {config_path}")
        return data

    config_path = Path(path)
    data = read(config_path)
    if "base_config" in data:
        base_name = data.pop("base_config")
        if not isinstance(base_name, str) or not base_name.strip():
            raise RuntimeError(f"base_config must be a YAML path: {config_path}")
        base_path = config_path.parent / Path(base_name).expanduser()
        base = read(base_path)
        if "base_config" in base:
            raise RuntimeError(f"Nested MOLA base_config is not supported: {base_path}")
        if not isinstance(base.get("mola"), dict):
            raise RuntimeError(f"Base config must contain a 'mola:' mapping: {base_path}")
        for section in ("mola", "mola_pipeline", "mola_env"):
            if section in data:
                base[section] = {**(base.get(section) or {}), **(data[section] or {})}
        unknown = set(data) - {"mola", "mola_pipeline", "mola_env"}
        if unknown:
            raise RuntimeError(f"Unknown MOLA overlay keys: {sorted(unknown)}")
        data = base

    if not isinstance(data.get("mola"), dict):
        raise RuntimeError(f"Config must contain a 'mola:' mapping: {config_path}")
    return data


def _resolve_override(context, name: str, config_value: Any) -> Any:
    value = LaunchConfiguration(name).perform(context)
    return config_value if value == AUTO else value


def _resolved_topic_for_log(
    topic: str,
    namespace: str,
    use_namespace: bool,
) -> str:
    topic = topic.strip()
    if not topic:
        return "<empty>"
    if topic.startswith("/"):
        return topic

    relative = topic.lstrip("/")
    if use_namespace and namespace:
        return f"/{namespace}/{relative}"
    return f"/{relative}"


def _launch_setup(context, *args, **kwargs):
    del args, kwargs

    package_share = Path(get_package_share_directory("navigation_demo"))

    mode = LaunchConfiguration("mode").perform(context).strip().lower()
    config_file = LaunchConfiguration("config_file").perform(context).strip()

    if mode not in {"real", "sim"}:
        raise RuntimeError("mode must be either real or sim")
    if not config_file:
        config_file = str(package_share / "config" / "mola_config.yaml")

    config = _load_yaml(config_file)
    mola_cfg = dict(config["mola"])
    pipeline_env_actions, pipeline_env_values = _pipeline_environment_actions(config)

    # Shared MOLA settings plus optional simulator overlay. Runtime mode owns the clock unless explicitly
    # overridden by use_sim_time.
    sim_time_arg = LaunchConfiguration("use_sim_time").perform(context)
    mola_cfg["use_sim_time"] = (
        mode == "sim"
        if sim_time_arg == AUTO
        else _as_bool(sim_time_arg, "use_sim_time")
    )

    override_keys = [
        "use_namespace",
        "namespace",
        "use_namespaced_tf",
        "lidar_topic_name",
        "imu_topic_name",
        "mola_tf_base_link",
        "mola_bridge_odometry_frame",
        "gnss_mode",
        "use_rviz",
        "use_mola_gui",
        "start_active",
        "start_mapping_enabled",
        "generate_simplemap",
        "enforce_planar_motion",
    ]
    for key in override_keys:
        mola_cfg[key] = _resolve_override(
            context,
            key,
            mola_cfg.get(key, ""),
        )

    required_keys = (
        "use_namespace",
        "namespace",
        "use_namespaced_tf",
        "use_sim_time",
        "lidar_topic_name",
        "imu_topic_name",
        "mola_tf_base_link",
        "mola_bridge_odometry_frame",
        "use_imu_for_lio",
        "publish_localization_following_rep105",
        "forward_ros_tf_odom_to_mola",
        "use_state_estimator",
        "odom_topic_name",
        "start_active",
        "start_mapping_enabled",
        "enforce_planar_motion",
        "use_mola_gui",
        "use_rviz",
    )
    missing = [key for key in required_keys if key not in mola_cfg]
    if missing:
        raise RuntimeError(
            f"Missing required MOLA config keys in {config_file}: "
            f"{', '.join(missing)}"
        )

    use_namespace = _as_bool(mola_cfg["use_namespace"], "use_namespace")
    use_namespaced_tf = _as_bool(
        mola_cfg["use_namespaced_tf"], "use_namespaced_tf"
    )

    namespace = str(mola_cfg["namespace"]).strip().strip("/")
    mola_cfg["namespace"] = namespace
    if use_namespace and not namespace:
        raise RuntimeError("use_namespace=true but namespace is empty")

    mola_output_namespace = (
        LaunchConfiguration("mola_output_namespace")
        .perform(context)
        .strip()
        .strip("/")
    )

    lidar_topic = str(mola_cfg["lidar_topic_name"]).strip()
    imu_topic = str(mola_cfg["imu_topic_name"]).strip()
    if not lidar_topic:
        raise RuntimeError("lidar_topic_name must not be empty")
    if not imu_topic:
        raise RuntimeError("imu_topic_name must not be empty")

    # Sensor ownership:
    #   - MOLA consumes the field-preserving, downsampled Ouster branch.
    #   - hsky_self_filtering_ros applies post-Fusion cleanup on the obstacle branch.
    # Do not route the post-Fusion ROI/height-filtered obstacle cloud into MOLA:
    # those operations can remove geometry useful for registration.

    # REP-105 ownership for this navigation demo:
    #   MOLA                    : map -> odom
    #   EKF / simulator GT      : odom -> base_forward_link
    #   robot_state_publisher   : base_forward_link -> base_footprint
    #                             base_forward_link -> base_link -> sensors
    #
    # For StateEstimationSimple + REP-105, current MOLA requires the external
    # odometry to enter through TF, not odom_topic_name. The latter is the
    # direct nav_msgs/Odometry observation path and is mutually exclusive with
    # forward_ros_tf_odom_to_mola.
    if _as_bool(mola_cfg["use_state_estimator"], "use_state_estimator"):
        raise RuntimeError(
            "navigation_demo uses MOLA StateEstimationSimple + REP-105. "
            "Set use_state_estimator=false."
        )

    if not _as_bool(
        mola_cfg["publish_localization_following_rep105"],
        "publish_localization_following_rep105",
    ):
        raise RuntimeError(
            "publish_localization_following_rep105 must be true: "
            "MOLA must own map -> odom, not map -> the configured robot base."
        )

    if not _as_bool(
        mola_cfg["forward_ros_tf_odom_to_mola"],
        "forward_ros_tf_odom_to_mola",
    ):
        raise RuntimeError(
            "forward_ros_tf_odom_to_mola must be true so MOLA consumes "
            "the external EKF/simulator odom-to-base TF."
        )

    if str(mola_cfg["odom_topic_name"]).strip():
        raise RuntimeError(
            "odom_topic_name must be empty in this REP-105 Simple-estimator "
            "configuration. The external local-odometry message and its "
            "odom-to-base TF come from the same local estimator; "
            "MOLA consumes the TF path to avoid duplicate odometry observations."
        )

    odom_frame = str(mola_cfg["mola_bridge_odometry_frame"]).strip()
    base_frame = str(mola_cfg["mola_tf_base_link"]).strip()
    if not odom_frame:
        raise RuntimeError("mola_bridge_odometry_frame must not be empty")
    if not base_frame:
        raise RuntimeError("mola_tf_base_link must not be empty")

    mola_share = Path(get_package_share_directory("mola_lidar_odometry"))
    upstream_launch = (
        mola_share / "ros2-launchs" / "ros2-lidar-odometry.launch.py"
    )
    if not upstream_launch.is_file():
        raise RuntimeError(
            f"Cannot find MOLA ROS 2 launch file: {upstream_launch}"
        )

    mola_launch_arguments = {
        key: _as_launch_string(value) for key, value in mola_cfg.items()
    }
    mola_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(upstream_launch)),
        launch_arguments=mola_launch_arguments.items(),
    )

    # Keep MOLA-owned data products easy to discover without moving sensor
    # inputs or TF. Explicit remaps are safer than an extra PushRosNamespace.
    mola_output_topics = (
        "lidar_odometry/localmap_points",
        "lidar_odometry/metadata",
        "lidar_odometry/pose",
        "lidar_odometry/pose_quality",
        "mola_diagnostics/lidar_odom/status",
    )

    remap_actions = []
    if mola_output_namespace:
        for topic in mola_output_topics:
            source = _resolved_topic_for_log(topic, namespace, use_namespace)
            if topic.startswith("mola_diagnostics/"):
                target_relative = (
                    f"{mola_output_namespace}/diagnostics/"
                    f"{topic[len('mola_diagnostics/') :]}"
                )
            else:
                target_relative = f"{mola_output_namespace}/{topic}"

            target = _resolved_topic_for_log(
                target_relative, namespace, use_namespace
            )
            remap_actions.append(SetRemap(src=source, dst=target))

    # Keep MOLA-specific environment overrides scoped to this include. This is
    # important when several robots/stacks are launched in the same parent
    # process. The URDF/RSP owns the static transforms from base_forward_link
    # to base_footprint and base_link, so disable MOLA's optional footprint
    # helper only inside this MOLA group.
    disable_mola_footprint_helper = SetEnvironmentVariable(
        name="MOLA_TF_FOOTPRINT_LINK",
        value="",
    )

    mola = GroupAction(
        actions=[
            disable_mola_footprint_helper,
            *pipeline_env_actions,
            *remap_actions,
            mola_include,
        ],
        scoped=True,
    )

    resolved_lidar = _resolved_topic_for_log(
        lidar_topic, namespace, use_namespace
    )
    resolved_imu = _resolved_topic_for_log(
        imu_topic, namespace, use_namespace
    )

    print("[navigation_demo] Selected MOLA config:", config_file)
    print("[navigation_demo] mode:", mode)
    print(
        "[navigation_demo] namespace:",
        namespace if use_namespace else "<none>",
    )
    print(
        "[navigation_demo] TF topics:",
        (
            f"/{namespace}/tf and /{namespace}/tf_static"
            if use_namespace and use_namespaced_tf
            else "/tf and /tf_static"
        ),
    )
    print(
        "[navigation_demo] Local odometry TF expected:",
        f"{odom_frame} -> {base_frame}",
        "(EKF or simulator ground truth)",
    )
    print(
        "[navigation_demo] MOLA odometry ingress:",
        "TF",
        f"({odom_frame} -> {base_frame}); nav_msgs/Odometry topic is not duplicated",
    )
    print(
        "[navigation_demo] TF ownership:",
        f"map -> {odom_frame} (MOLA),",
        f"{odom_frame} -> {base_frame} (local odometry)",
    )
    print("[navigation_demo] MOLA LiDAR input:", resolved_lidar)
    print("[navigation_demo] MOLA IMU input:", resolved_imu)
    print("[navigation_demo] MOLA pipeline env overrides:",
          pipeline_env_values if pipeline_env_values else "<upstream defaults>")
    print(
        "[navigation_demo] MOLA footprint helper: disabled; "
        "robot_state_publisher owns base_forward_link -> base_footprint "
        "and base_forward_link -> base_link"
    )

    return [mola]


def generate_launch_description() -> LaunchDescription:
    arguments = [
        DeclareLaunchArgument(
            "mode",
            default_value="sim",
            choices=["real", "sim"],
            description="Runtime mode; controls simulation time independently of config_file.",
        ),
        DeclareLaunchArgument(
            "config_file",
            default_value="",
            description="Optional absolute MOLA/demo YAML path.",
        ),
        DeclareLaunchArgument(
            "mola_output_namespace",
            default_value="mola",
            description=(
                "Subnamespace only for MOLA-owned output topics; empty keeps "
                "upstream names."
            ),
        ),
        DeclareLaunchArgument(
            "use_namespace",
            default_value=AUTO,
            choices=[AUTO, "true", "false", "True", "False"],
        ),
        DeclareLaunchArgument(
            "namespace",
            default_value=AUTO,
        ),
        DeclareLaunchArgument(
            "use_namespaced_tf",
            default_value=AUTO,
            choices=[AUTO, "true", "false", "True", "False"],
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value=AUTO,
            choices=[AUTO, "true", "false", "True", "False"],
        ),
        DeclareLaunchArgument("lidar_topic_name", default_value=AUTO),
        DeclareLaunchArgument("imu_topic_name", default_value=AUTO),
        DeclareLaunchArgument("mola_tf_base_link", default_value=AUTO),
        DeclareLaunchArgument(
            "mola_bridge_odometry_frame",
            default_value=AUTO,
            description="REP-105 odometry frame; normally odom.",
        ),
        DeclareLaunchArgument(
            "gnss_mode",
            default_value=AUTO,
            choices=[AUTO, "none", "log_only", "live_georef", "relocalize"],
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value=AUTO,
            choices=[AUTO, "true", "false", "True", "False"],
        ),
        DeclareLaunchArgument(
            "use_mola_gui",
            default_value=AUTO,
            choices=[AUTO, "true", "false", "True", "False"],
        ),
        DeclareLaunchArgument(
            "start_active",
            default_value=AUTO,
            choices=[AUTO, "true", "false", "True", "False"],
        ),
        DeclareLaunchArgument(
            "start_mapping_enabled",
            default_value=AUTO,
            choices=[AUTO, "true", "false", "True", "False"],
        ),
        DeclareLaunchArgument(
            "generate_simplemap",
            default_value=AUTO,
            choices=[AUTO, "true", "false", "True", "False"],
        ),
        DeclareLaunchArgument(
            "enforce_planar_motion",
            default_value=AUTO,
            choices=[AUTO, "true", "false", "True", "False"],
        ),
    ]

    return LaunchDescription(
        arguments
        + [
            OpaqueFunction(function=_launch_setup),
        ]
    )
