#!/usr/bin/env python3
"""Top-level navigation_demo bringup.

This launch delegates ownership to the existing subsystem launches:

- The platform supplies the robot TF and filtered LiDAR topics.
- mola_mapping.launch.py owns MOLA localization/mapping.
- this top-level launch owns the shared OctoMap -> conservative OccupancyGrid.
- this top-level launch owns GlobalPlanManager and selects its planner service.
- Exactly one configured planner (Simple A* or custom State Lattice) owns
  MakePlanTo. Both consume the shared OctoMap grid; no Nav2 planner server.
- navigation_controller.launch.py selects the controller.
- collision_monitor.launch.py owns the downstream velocity chain when selected
  by the controller launch.
- this top-level launch owns the single shared navigation RViz instance so the
  same goal/path/controller-panel UI is available with either planner.

Do not include collision_monitor.launch.py here: navigation_controller.launch.py
already starts Collision Monitor and the safety release limiter in ``full`` mode.
The planner must not launch OctoMap, GlobalPlanManager, or RViz.
"""

from __future__ import annotations

import atexit
import os
import math
from pathlib import Path
import shlex
import shutil
import signal
import tempfile
import time
from typing import Any

import yaml
from ament_index_python.packages import get_package_share_directory
from hsky_common.launch_inputs import resolve_platform_file
from hsky_robot_envelope import load_envelope
from navigation_demo.launch_inputs import resolve_safety_mode
from hsky_self_filtering_ros.topic_contract import (
    obstacle_output_topic, ros_parameter_overrides, shared_topic,
)
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.launch_description_sources.python_launch_file_utilities import (
    load_python_launch_file_as_module,
)
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


AUTO = "__config__"
PACKAGE_NAME = "navigation_demo"
DEFAULT_CONFIG = "navigation_bringup.yaml"
# Startup-only selection. Keep backend/package/launch/config/service ownership here.
PLANNER_BACKENDS = {
    "simple_astar": {
        "package": "simple_astar_planner",
        "launch": "simple_astar.launch.py",
        "config": "simple_astar.yaml",
        "label": "Simple A*",
        "node": "simple_astar_planner_node",
    },
    "state_lattice": {
        "package": "husky_state_lattice_planner",
        "launch": "state_lattice.launch.py",
        "config": "state_lattice.yaml",
        "label": "State Lattice",
        "node": "husky_state_lattice_planner_node",
    },
}


def _as_bool(value: Any, name: str) -> bool:
    if isinstance(value, bool):
        return value
    text = str(value).strip().lower()
    if text in {"true", "1", "yes", "on"}:
        return True
    if text in {"false", "0", "no", "off"}:
        return False
    raise RuntimeError(f"{name} must be boolean, got {value!r}")


def _launch_bool(value: bool) -> str:
    return "true" if value else "false"


def _load_yaml(path: Path) -> dict[str, Any]:
    if not path.is_file():
        raise RuntimeError(f"Bringup config does not exist: {path}")
    with path.open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}
    bringup = data.get("bringup")
    if not isinstance(bringup, dict):
        raise RuntimeError(f"Bringup config must contain a 'bringup:' mapping: {path}")
    return dict(bringup)


def _mapping(parent: dict[str, Any], key: str) -> dict[str, Any]:
    value = parent.get(key, {})
    if not isinstance(value, dict):
        raise RuntimeError(f"bringup.{key} must be a mapping")
    return dict(value)


def _resolve_package_file(package_share: Path, value: Any, kind: str) -> Path:
    text = str(value).strip()
    if not text:
        raise RuntimeError(f"Missing bringup config path for {kind}")
    if text.startswith("package://"):
        return Path(resolve_platform_file(text, f"{kind} config"))
    path = Path(text).expanduser()
    if not path.is_absolute():
        path = package_share / "config" / path
    return Path(resolve_platform_file(str(path), f"{kind} config"))


def _resolve_rviz_file(package_share: Path, value: Any) -> Path:
    """Resolve the top-level navigation RViz configuration.

    Relative paths are intentionally resolved under <navigation_demo>/rviz/,
    not config/, because the RViz file belongs to the navigation UI.
    """
    text = str(value).strip()
    if not text:
        raise RuntimeError(
            "bringup.visualization.navigation_rviz_config must not be empty "
            "when navigation_rviz=true"
        )
    path = Path(text).expanduser()
    if not path.is_absolute():
        path = package_share / "rviz" / path
    if not path.is_file():
        raise RuntimeError(f"Navigation RViz config does not exist: {path}")
    return path


def _disable_rviz_displays(config_file: Path, display_names: set[str]) -> Path:
    """Save a launch-local RViz config with only the selected displays disabled."""
    with config_file.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise RuntimeError(f"RViz config must contain a YAML mapping: {config_file}")

    def disable(displays):
        for display in displays:
            if display.get("Name") in display_names:
                display["Enabled"] = False
                display["Value"] = False
            disable(display.get("Displays", []))

    disable(config.get("Visualization Manager", {}).get("Displays", []))
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", suffix=".rviz", delete=False) as stream:
        yaml.safe_dump(config, stream, sort_keys=False)
        output_file = Path(stream.name)
    atexit.register(output_file.unlink, missing_ok=True)
    return output_file


def _load_mapping(path: Path, section: str) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}
    value = data.get(section)
    if not isinstance(value, dict):
        raise RuntimeError(f"{path} must contain a '{section}:' mapping")
    return dict(value)


def _resolved_topic(topic: str, namespace: str, use_namespace: bool) -> str:
    text = topic.strip()
    if not text:
        return ""
    if text.startswith("/"):
        return "/" + "/".join(part for part in text.split("/") if part)
    prefix = namespace if use_namespace else ""
    return "/" + "/".join(part for part in (prefix, text) if part)


def _override(context: LaunchContext, name: str, configured: str) -> str:
    value = LaunchConfiguration(name).perform(context).strip()
    return configured if value == AUTO else value


def _include(launch_file: Path, arguments: dict[str, str]) -> IncludeLaunchDescription:
    if not launch_file.is_file():
        raise RuntimeError(f"Included launch file does not exist: {launch_file}")
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(launch_file)),
        launch_arguments=arguments.items(),
    )


def _select_terminal() -> str:
    """Return a supported graphical terminal executable."""
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise RuntimeError(
            "terminal_mode=separate requires a graphical desktop "
            "(DISPLAY or WAYLAND_DISPLAY). Use terminal_mode=single for SSH/headless use."
        )

    for executable in ("gnome-terminal", "xterm", "konsole"):
        if shutil.which(executable):
            return executable

    raise RuntimeError(
        "terminal_mode=separate requested, but none of these terminals is installed: "
        "gnome-terminal, xterm, konsole"
    )


def _terminal_command(
    title: str,
    command_parts: list[str],
    terminal: str,
    pgid_file: Path,
) -> ExecuteProcess:
    """Run a command in its own supervised graphical terminal."""
    command_text = " ".join(shlex.quote(part) for part in command_parts)

    # setsid makes the shell's PID its group ID. --wait keeps the graphical
    # terminal attached even when setsid forks before executing the shell.
    child_script = (
        f"umask 077; "
        f"printf '%s\\n' \"$$\" > {shlex.quote(str(pgid_file))}; "
        f"exec {command_text}"
    )
    shell_command = "exec setsid --wait bash -lc " + shlex.quote(child_script)

    if terminal == "gnome-terminal":
        command = [
            terminal,
            "--wait",
            "--title",
            title,
            "--",
            "bash",
            "-lc",
            shell_command,
        ]
    elif terminal == "xterm":
        command = [
            terminal,
            "-T",
            title,
            "-e",
            "bash",
            "-lc",
            shell_command,
        ]
    elif terminal == "konsole":
        command = [
            terminal,
            "-p",
            f"tabtitle={title}",
            "-e",
            "bash",
            "-lc",
            shell_command,
        ]
    else:
        raise RuntimeError(f"Unsupported terminal executable: {terminal!r}")

    return ExecuteProcess(
        cmd=command,
        output="screen",
        name=f"{title.lower().replace(' ', '_')}_terminal",
    )


def _subsystem_action(
    terminal_mode: str,
    title: str,
    launch_file: Path,
    arguments: dict[str, str],
    terminal: str | None,
    pgid_file: Path | None,
    launch_package: str = PACKAGE_NAME,
):
    if terminal_mode == "single":
        return _include(launch_file, arguments)
    if terminal is None or pgid_file is None:
        raise RuntimeError(
            "Internal error: separate terminal mode has no terminal/PGID file"
        )
    if not launch_file.is_file():
        raise RuntimeError(f"Included launch file does not exist: {launch_file}")
    command = [
        "ros2", "launch", launch_package, launch_file.name,
        *(f"{name}:={value}" for name, value in arguments.items()),
    ]
    return _terminal_command(title, command, terminal, pgid_file)


def _read_pgid(path: Path) -> int | None:
    """Read one child PGID safely; return None if the child never started."""
    try:
        raw = path.read_text(encoding="utf-8").strip()
    except FileNotFoundError:
        return None
    except OSError as exc:
        print(f"[navigation_demo bringup] cannot read PGID file {path}: {exc}")
        return None

    try:
        pgid = int(raw)
    except ValueError:
        print(
            f"[navigation_demo bringup] ignoring invalid PGID file "
            f"{path}: {raw!r}"
        )
        return None

    if pgid <= 1:
        print(
            f"[navigation_demo bringup] refusing unsafe PGID {pgid} from {path}"
        )
        return None

    # Never allow a bad/stale file to signal the supervisor's own process group.
    if pgid == os.getpgrp():
        print(
            "[navigation_demo bringup] refusing to signal supervisor process "
            f"group {pgid}"
        )
        return None

    return pgid


def _process_group_exists(pgid: int) -> bool:
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        # Same-user children should not hit this. Treat it as alive so we do not
        # falsely claim shutdown succeeded.
        return True


def _wait_for_group_exit(pgid: int, timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if not _process_group_exists(pgid):
            return True
        time.sleep(0.05)
    return not _process_group_exists(pgid)


def _signal_group(
    label: str,
    pgid: int,
    sig: signal.Signals,
) -> None:
    try:
        os.killpg(pgid, sig)
        print(
            f"[navigation_demo bringup] {label}: sent "
            f"{sig.name} to process group {pgid}"
        )
    except ProcessLookupError:
        pass
    except PermissionError as exc:
        print(
            f"[navigation_demo bringup] {label}: cannot signal process "
            f"group {pgid}: {exc}"
        )


def _stop_child_group(
    label: str,
    pgid_file: Path,
    sigint_timeout_s: float,
) -> None:
    """Gracefully stop one externally launched ROS 2 subsystem.

    Escalation is bounded:
      SIGINT -> wait -> SIGTERM -> wait -> SIGKILL.
    """
    pgid = _read_pgid(pgid_file)
    if pgid is None:
        print(
            f"[navigation_demo bringup] {label}: no active child process group"
        )
        return

    if not _process_group_exists(pgid):
        try:
            pgid_file.unlink(missing_ok=True)
        except OSError:
            pass
        return

    _signal_group(label, pgid, signal.SIGINT)
    if _wait_for_group_exit(pgid, sigint_timeout_s):
        try:
            pgid_file.unlink(missing_ok=True)
        except OSError:
            pass
        return

    print(
        f"[navigation_demo bringup] {label}: graceful SIGINT timeout; "
        "escalating to SIGTERM"
    )
    _signal_group(label, pgid, signal.SIGTERM)
    if _wait_for_group_exit(pgid, 1.0):
        try:
            pgid_file.unlink(missing_ok=True)
        except OSError:
            pass
        return

    print(
        f"[navigation_demo bringup] {label}: SIGTERM timeout; "
        "forcing SIGKILL"
    )
    _signal_group(label, pgid, signal.SIGKILL)
    _wait_for_group_exit(pgid, 0.5)
    try:
        pgid_file.unlink(missing_ok=True)
    except OSError:
        pass


def _shutdown_external_launches(
    context: LaunchContext,
    *,
    runtime_dir: Path,
    controller_pgid_file: Path,
    planner_pgid_file: Path,
    planner_label: str,
    mola_pgid_file: Path,
    topic_rate_pgid_file: Path,
):
    """Stop separate-terminal launches when the supervisor receives Ctrl+C.

    Shutdown order intentionally removes motion generation first:
      1. controller + Safety
      2. selected global planner
      3. MOLA
      4. Topic Rate Monitor
    """
    del context

    print(
        "[navigation_demo bringup] supervisor shutdown: stopping external "
        "subsystems..."
    )

    _stop_child_group(
        "controller + Safety",
        controller_pgid_file,
        sigint_timeout_s=3.0,
    )
    _stop_child_group(
        planner_label,
        planner_pgid_file,
        sigint_timeout_s=2.0,
    )
    _stop_child_group(
        "MOLA",
        mola_pgid_file,
        sigint_timeout_s=2.0,
    )
    _stop_child_group(
        "Topic Rate Monitor",
        topic_rate_pgid_file,
        sigint_timeout_s=1.0,
    )

    try:
        shutil.rmtree(runtime_dir)
    except FileNotFoundError:
        pass
    except OSError as exc:
        print(
            f"[navigation_demo bringup] could not remove runtime directory "
            f"{runtime_dir}: {exc}"
        )

    print(
        "[navigation_demo bringup] external subsystem shutdown complete; "
        "continuing normal launch shutdown."
    )
    return []


def _launch_setup(context: LaunchContext):
    package_share = Path(get_package_share_directory(PACKAGE_NAME))
    launch_dir = package_share / "launch"

    config_arg = LaunchConfiguration("config_file").perform(context).strip()
    config_file = (
        Path(config_arg).expanduser()
        if config_arg
        else package_share / "config" / DEFAULT_CONFIG
    )
    cfg = _load_yaml(config_file)

    start_cfg = _mapping(cfg, "start")
    planner_cfg = _mapping(cfg, "planner")
    planner_backend = _override(
        context, "planner_backend", str(planner_cfg.get("backend", "simple_astar"))
    ).strip().lower()
    if planner_backend not in PLANNER_BACKENDS:
        raise RuntimeError(
            f"Invalid bringup.planner.backend={planner_backend!r}; "
            f"choose one of {', '.join(PLANNER_BACKENDS)}"
        )
    planner_spec = PLANNER_BACKENDS[planner_backend]
    shared_map_cfg = _mapping(cfg, "shared_map")
    interfaces_cfg = _mapping(cfg, "interfaces")
    safety_cfg = _mapping(cfg, "safety")
    controller_cfg = _mapping(cfg, "controller")
    controller_backend = _override(
        context, "controller_backend",
        str(controller_cfg.get("backend", "adaptive_pure_pursuit")),
    ).strip().lower()
    if controller_backend not in {"adaptive_pure_pursuit", "nonlinear_pose"}:
        raise RuntimeError("controller_backend must be adaptive_pure_pursuit or nonlinear_pose")
    configs_cfg = _mapping(cfg, "configs")
    visualization_cfg = _mapping(cfg, "visualization")
    logging_cfg = _mapping(cfg, "logging")
    if "real_sensor_processing" in cfg:
        raise RuntimeError(
            "Remove bringup.real_sensor_processing from the navigation config. "
            "Start filtering from the platform or lidar_filtering.launch.py. "
            "Move any custom robot envelope to bringup.configs.robot_envelope."
        )
    monitoring_cfg = _mapping(cfg, "monitoring")
    topic_rate_cfg = _mapping(monitoring_cfg, "topic_rate_monitor")

    mode = _override(context, "mode", str(cfg.get("mode", "sim"))).lower()
    if mode not in {"real", "sim"}:
        raise RuntimeError("mode must be 'real' or 'sim'")

    sim_backend = _override(context, "sim_backend", str(cfg.get("sim_backend", "gazebo"))).strip().lower()
    if sim_backend not in {"gazebo", "mujoco"}:
        raise RuntimeError("sim_backend must be gazebo or mujoco")
    if mode != "sim" and sim_backend == "mujoco":
        raise RuntimeError("sim_backend=mujoco requires mode=sim")

    planner_label = planner_spec["label"]

    terminal_mode = _override(
        context,
        "terminal_mode",
        str(cfg.get("terminal_mode", "single")),
    ).lower()
    if terminal_mode not in {"single", "separate"}:
        raise RuntimeError("terminal_mode must be 'single' or 'separate'")
    terminal = _select_terminal() if terminal_mode == "separate" else None

    runtime_dir: Path | None = None
    mola_pgid_file: Path | None = None
    planner_pgid_file: Path | None = None
    controller_pgid_file: Path | None = None
    topic_rate_pgid_file: Path | None = None
    if terminal_mode == "separate":
        runtime_dir = Path(
            tempfile.mkdtemp(prefix="navigation_demo_bringup_")
        )
        mola_pgid_file = runtime_dir / "mola.pgid"
        planner_pgid_file = runtime_dir / "planner.pgid"
        controller_pgid_file = runtime_dir / "app_safety.pgid"
        topic_rate_pgid_file = runtime_dir / "topic_rate_monitor.pgid"

    namespace = str(cfg.get("namespace", "husky")).strip().strip("/")
    use_namespace = _as_bool(cfg.get("use_namespace", True), "bringup.use_namespace")
    use_namespaced_tf = _as_bool(
        cfg.get("use_namespaced_tf", True), "bringup.use_namespaced_tf"
    )
    if use_namespace and not namespace:
        raise RuntimeError("bringup.namespace must not be empty when use_namespace=true")

    use_sim_time_cfg = str(cfg.get("use_sim_time", "auto")).strip().lower()
    if use_sim_time_cfg not in {"auto", "true", "false"}:
        raise RuntimeError("bringup.use_sim_time must be auto, true, or false")
    # The MOLA wrapper uses '__config__' for mode-derived sim time;
    # both planner launches and controller accept 'auto'.
    mola_use_sim_time = AUTO if use_sim_time_cfg == "auto" else use_sim_time_cfg
    common_use_sim_time = use_sim_time_cfg

    start_mola = _as_bool(start_cfg.get("mola", True), "bringup.start.mola")
    start_planner = _as_bool(
        start_cfg.get("planner", True),
        "bringup.start.planner",
    )
    start_shared_map = _as_bool(
        start_cfg.get("shared_map", True),
        "bringup.start.shared_map",
    )
    start_global_plan_manager = _as_bool(
        start_cfg.get("global_plan_manager", True),
        "bringup.start.global_plan_manager",
    )
    if start_planner and not start_shared_map:
        raise RuntimeError(
            "Selected planner requires the top-level shared OccupancyGrid; "
            "bringup.start.shared_map must be true."
        )
    if start_planner and not start_global_plan_manager:
        raise RuntimeError(
            "Planner execution through RViz/controller requires GlobalPlanManager; "
            "bringup.start.global_plan_manager must be true."
        )
    # Controller process-level gate. Unlike controller.enabled_at_startup,
    # false here means the controller and its downstream safety chain are not
    # launched at all. The launch argument is useful for plan-only/dry-run use.
    start_controller = _as_bool(
        _override(
            context,
            "start_controller",
            str(start_cfg.get("controller", True)),
        ),
        "start_controller / bringup.start.controller",
    )

    safety_mode = resolve_safety_mode(
        _override(context, "safety_mode", str(safety_cfg.get("mode", "full"))),
        mode, start_controller=start_controller,
    )

    start_topic_rate_monitor = _as_bool(
        topic_rate_cfg.get("enabled", False),
        "bringup.monitoring.topic_rate_monitor.enabled",
    )

    # Only require/validate controller-specific configuration when the
    # controller process is actually requested. This keeps plan-only bringup
    # independent from controller/Collision-Monitor configuration files.
    enabled_at_startup = False
    controller_api = {
        "start_service": "navigation_controller/start",
        "stop_service": "navigation_controller/stop",
        "completion_topic": "navigation_controller/completion",
        "terminal_replan_request_topic": "navigation_controller/terminal_replan_request",
        "general_replan_request_topic": "navigation_controller/general_replan_request",
        "controller_backend_topic": "navigation_controller/backend",
        "controller_enabled_topic": "navigation_controller/enabled",
        "controller_state_topic": "navigation_controller/state",
        "tracking_error_topic": "navigation_controller/tracking_error",
        "tracking_error_peak_topic": "navigation_controller/tracking_error_peak",
        "tracking_error_limit_topic": "navigation_controller/tracking_error_limit",
        "tracking_yaw_error_topic": "navigation_controller/tracking_yaw_error",
        "tracking_yaw_error_peak_topic": "navigation_controller/tracking_yaw_error_peak",
        "tracking_slowdown_active_topic": "navigation_controller/tracking_slowdown_active",
        "terminal_recovery_status_topic": "navigation_controller/terminal_recovery_status",
    }
    controller_params = {
        **controller_api,
        "global_plan_topic": "navigation/global_plan",
        "cmd_vel_topic": "navigation_controller/cmd_vel",
    }
    controller_config: Path | None = None
    if start_controller:
        enabled_at_startup = _as_bool(
            controller_cfg.get("enabled_at_startup", False),
            "bringup.controller.enabled_at_startup",
        )
        profile_key = (
            "nonlinear_pose_tracker" if controller_backend == "nonlinear_pose"
            else "adaptive_pure_pursuit"
        )
        default_profile = (
            "nonlinear_pose_tracker.yaml" if controller_backend == "nonlinear_pose"
            else "adaptive_pure_pursuit.yaml"
        )
        controller_config = _resolve_package_file(
            package_share,
            configs_cfg.get(profile_key, default_profile),
            "Selected controller",
        )
        controller_params.update(ros_parameter_overrides(
            controller_config, "navigation_controller", namespace if use_namespace else ""
        ))

    if start_mola:
        mola_selection = configs_cfg.get("mola", "auto")
        if mola_selection == "auto":
            mola_selection = ("mola_config_mujoco.yaml"
                              if mode == "sim" and sim_backend == "mujoco"
                              else "mola_config.yaml")
        mola_config = _resolve_package_file(package_share, mola_selection, "MOLA")

    # Mapping reads the manager's frames. Tracking also shares its grid policy.
    manager_params_base = {}
    if start_shared_map or start_global_plan_manager or start_controller:
        global_plan_manager_config = _resolve_package_file(
            package_share,
            configs_cfg.get("global_plan_manager", "global_plan_manager.yaml"),
            "GlobalPlanManager",
        )
        manager_params_base = _load_mapping(
            global_plan_manager_config, "global_plan_manager"
        )
        if mode == "real":
            # Also protect manager and rotation checks if a grid still contains -1.
            manager_params_base["grid_unknown_is_obstacle"] = True

    octomap_topics = {}
    if start_shared_map:
        octomap_config = _resolve_package_file(
            package_share, configs_cfg.get("octomap", "octomap_config.yaml"), "OctoMap"
        )
        octomap_launch = load_python_launch_file_as_module(
            str(launch_dir / "octomap_navigation.launch.py")
        )
        octomap_topics, octomap_server_params = octomap_launch.load_octomap_config(octomap_config)
        if _as_bool(
            octomap_server_params.get("latch", False), "octomap_server.latch"
        ):
            raise RuntimeError(
                "Shared dynamic navigation OctoMap requires octomap_server.latch=false"
            )

    shared_octomap_input_topic = str(
        shared_map_cfg.get(
            "input_cloud_topic",
            octomap_topics.get(
                "input_cloud_topic",
                "sensors/lidar/ouster/points_downsampled",
            ),
        )
    ).strip()
    shared_raw_grid_topic = str(
        shared_map_cfg.get(
            "raw_grid_topic",
            octomap_topics.get(
                "projected_map_topic",
                "navigation/octomap/projected_map_raw",
            ),
        )
    ).strip()
    shared_planner_grid_topic = str(
        shared_map_cfg.get(
            "planner_grid_topic",
            "navigation/octomap/projected_map",
        )
    ).strip()
    if start_shared_map:
        shared_octomap_input_topic = shared_topic(
            shared_octomap_input_topic, "bringup.shared_map.input_cloud_topic"
        )
        shared_raw_grid_topic = shared_topic(
            shared_raw_grid_topic, "bringup.shared_map.raw_grid_topic"
        )
    if start_shared_map or start_controller:
        shared_planner_grid_topic = shared_topic(
            shared_planner_grid_topic, "bringup.shared_map.planner_grid_topic"
        )
    if (
        start_shared_map
        and _resolved_topic(shared_raw_grid_topic, namespace, use_namespace)
        == _resolved_topic(shared_planner_grid_topic, namespace, use_namespace)
    ):
        raise RuntimeError(
            "Shared raw OctoMap grid and planner grid must be distinct topics"
        )

    conservative_cfg = _mapping(shared_map_cfg, "conservative_grid") if start_shared_map else {}
    if start_shared_map and not _as_bool(
        conservative_cfg.get("enabled", True),
        "bringup.shared_map.conservative_grid.enabled",
    ):
        raise RuntimeError(
            "bringup.shared_map.conservative_grid.enabled must be true for the "
            "shared planner-independent navigation grid"
        )

    navigation_rviz = _as_bool(
        _override(
            context,
            "navigation_rviz",
            str(visualization_cfg.get("navigation_rviz", True)),
        ),
        "bringup.visualization.navigation_rviz",
    )

    # The planner, controller and viewer all use the selected Envelope.
    if start_global_plan_manager or start_planner or start_controller or navigation_rviz:
        robot_envelope_config = _resolve_package_file(
            Path(get_package_share_directory("hsky_robot_envelope")),
            configs_cfg.get("robot_envelope", "robot_envelope.yaml"),
            "Robot envelope",
        )
        envelope = load_envelope(robot_envelope_config)
        rect = envelope.footprint_rectangle("planning")
        planning_footprint = {
            "front": rect.front,
            "rear": rect.rear,
            "half_width": rect.half_width,
        }
        if str(manager_params_base.get("robot_frame", envelope.frame_id)) != envelope.frame_id:
            raise RuntimeError("GlobalPlanManager frame disagrees with shared envelope")

    # Resolve exactly one planner; manager uses its configured service at runtime.
    # The manager YAML can retain the Simple A* service as its standalone default.
    # No backend must ever start a second manager or publish robot commands.
    selected_planner_config: Path | None = None
    selected_planner_launch_file: Path | None = None
    selected_planner_package = planner_spec["package"]
    selected_planner_service = ""
    if start_planner or start_global_plan_manager:
        planner_share = Path(get_package_share_directory(selected_planner_package))
        selected_planner_config = _resolve_package_file(
            planner_share,
            configs_cfg.get(planner_backend, planner_spec["config"]),
            planner_label,
        )
        selected_planner_launch_file = planner_share / "launch" / planner_spec["launch"]
        if start_planner and not selected_planner_launch_file.is_file():
            raise RuntimeError(
                f"{planner_label} launch file does not exist: {selected_planner_launch_file}"
            )
        # Both planner launches read their root profile before applying the robot namespace.
        planner_params = ros_parameter_overrides(selected_planner_config, planner_spec["node"], "")
        selected_planner_service = str(planner_params.get("planner_service", "")).strip()
        if (not selected_planner_service or selected_planner_service.startswith("/")
                or selected_planner_service.endswith("/")
                or any(not part for part in selected_planner_service.split("/"))):
            raise RuntimeError(
                f"{planner_label} planner_service must be a non-empty relative ROS name"
            )
        # A planner_service value in global_plan_manager.yaml is only a default
        # for standalone manager launches. Never use it as a second authority
        # for top-level backend selection: the selected planner owns this name.

        # Both backends calculate the same hard footprint from the shared
        # profile at their own launch. Retain the lattice-only search padding.
        if planner_backend == "state_lattice":
            footprint_padding = float(
                planner_params.get("footprint_padding", math.nan)
            )
            if not (math.isfinite(footprint_padding) and footprint_padding >= 0.0):
                raise RuntimeError("State Lattice footprint_padding must be finite and >= 0")
        if str(planner_params.get("robot_frame", "")) != envelope.frame_id:
            raise RuntimeError("Planner frame disagrees with shared envelope")

        append_exact_goal = _as_bool(
            planner_params.get("append_exact_goal", False),
            f"{planner_backend}.append_exact_goal",
        )
        remove_exact_goal = _as_bool(
            manager_params_base.get("remove_appended_exact_goal", True),
            "global_plan_manager.remove_appended_exact_goal",
        )
        if not append_exact_goal or not remove_exact_goal:
            raise RuntimeError(
                f"{planner_label} append_exact_goal=true and manager "
                "remove_appended_exact_goal=true are both required"
            )
        if planner_backend == "state_lattice":
            planner_append_limit = float(
                planner_params.get("max_exact_goal_append_distance", math.nan)
            )
            manager_connection_limit = float(
                manager_params_base["terminal_goal_connection_max_distance"]
            )
            if (not math.isfinite(planner_append_limit)
                    or planner_append_limit <= 0.0
                    or planner_append_limit > manager_connection_limit + 1e-9):
                raise RuntimeError(
                    "State Lattice max_exact_goal_append_distance exceeds the "
                    "manager terminal_goal_connection_max_distance"
                )

    topic_rate_monitor_config: Path | None = None
    if start_topic_rate_monitor:
        topic_rate_monitor_config = _resolve_package_file(
            Path(get_package_share_directory("hsky_self_filtering_ros")),
            topic_rate_cfg.get("config", "tools/topic_rate_monitor.yaml"),
            "Topic rate monitor",
        )

    collision_config: Path | None = None
    limiter_config: Path | None = None
    if start_controller and safety_mode == "full":
        collision_config = _resolve_package_file(
            package_share,
            configs_cfg.get("collision_monitor", "collision_monitor.yaml"),
            "Collision Monitor",
        )
    if start_controller and safety_mode in {"limiter", "full"}:
        limiter_config = _resolve_package_file(
            package_share,
            configs_cfg.get("safety_release_limiter", "safety_release_limiter.yaml"),
            "Safety release limiter",
        )

    manager_global_frame = str(
        manager_params_base.get("global_frame", "map")
    ).strip()
    manager_robot_frame = str(
        manager_params_base.get("robot_frame", "base_footprint")
    ).strip()
    if not manager_global_frame or not manager_robot_frame:
        raise RuntimeError(
            "GlobalPlanManager global_frame/robot_frame must not be empty"
        )
    if manager_global_frame.startswith("/") or manager_robot_frame.startswith("/"):
        raise RuntimeError(
            "GlobalPlanManager global_frame/robot_frame must not start with '/'"
        )

    if start_planner or start_global_plan_manager:
        if selected_planner_config is None:
            raise RuntimeError("Internal error: selected planner config is unresolved")
        planner_global_frame = str(planner_params.get("global_frame", "")).strip()
        planner_robot_frame = str(planner_params.get("robot_frame", "")).strip()
        planner_grid_source = str(planner_params.get("grid_source", "")).strip().lower()
        if planner_grid_source != "octomap":
            raise RuntimeError(
                f"{planner_label} must use grid_source=octomap with the shared map; "
                f"got {planner_grid_source!r}"
            )
        if planner_global_frame != manager_global_frame:
            raise RuntimeError(
                f"{planner_label}/manager global-frame mismatch: "
                f"{planner_global_frame!r} != {manager_global_frame!r}"
            )
        if planner_robot_frame != manager_robot_frame:
            raise RuntimeError(
                f"{planner_label}/manager robot-frame mismatch: "
                f"{planner_robot_frame!r} != {manager_robot_frame!r}"
            )

    raw_topic = str(
        safety_cfg.get("raw_cmd_vel_topic", "navigation_controller/cmd_vel_raw")
    ).strip()
    collision_filtered_topic = str(
        safety_cfg.get(
            "collision_filtered_cmd_vel_topic",
            "navigation_controller/cmd_vel_collision_filtered",
        )
    ).strip()
    final_topic = str(
        safety_cfg.get("final_cmd_vel_topic", "navigation_controller/cmd_vel")
    ).strip()
    obstacle_config = LaunchConfiguration("post_fusion_cleanup_config").perform(context)
    obstacle_cloud_override = LaunchConfiguration("obstacle_cloud_topic").perform(context).strip()
    collision_cloud = ""
    viewer_uses_obstacle_source = navigation_rviz and "local_obstacles_topic" not in visualization_cfg
    if (start_controller and safety_mode == "full") or viewer_uses_obstacle_source:
        collision_cloud = obstacle_output_topic(
            obstacle_config, namespace if use_namespace else "",
            obstacle_cloud_override or str(safety_cfg.get("collision_monitor_pointcloud_topic", "")).strip(),
        )

    hold_topic = ""
    hold_timeout = ""
    monitor_replanning = start_global_plan_manager and _as_bool(
        manager_params_base.get("collision_monitor_replanning_enabled", True),
        "collision_monitor_replanning_enabled",
    )
    manager_hold_enabled = monitor_replanning and _as_bool(
        manager_params_base.get("collision_monitor_release_gate_enabled", True),
        "collision_monitor_release_gate_enabled",
    )
    if start_controller and manager_hold_enabled and safety_mode != "full":
        raise RuntimeError("The manager's protective HOLD requires safety_mode=full")
    if start_controller and safety_mode in {"limiter", "full"}:
        raw_topic = shared_topic(raw_topic, "bringup.safety.raw_cmd_vel_topic")
        if safety_mode == "full":
            collision_filtered_topic = shared_topic(
                collision_filtered_topic, "bringup.safety.collision_filtered_cmd_vel_topic"
            )
            collision_cloud = shared_topic(
                collision_cloud, "bringup.safety.collision_monitor_pointcloud_topic"
            )
        if manager_hold_enabled:
            hold_topic = shared_topic(
                manager_params_base.get(
                    "collision_monitor_protective_hold_topic",
                    "navigation/collision_protective_hold",
                ),
                "collision_monitor_protective_hold_topic",
            )
            tick_rate = float(manager_params_base.get("manager_tick_rate_hz", 5.0))
            if not math.isfinite(tick_rate) or not 0.0 < tick_rate <= 20.0:
                raise RuntimeError("manager_tick_rate_hz must be in (0, 20]")
            hold_timeout = str(max(1.0, 3.0 / tick_rate))

    if start_controller:
        final_topic = shared_topic(final_topic, "bringup.safety.final_cmd_vel_topic")
        resolved_final = _resolved_topic(final_topic, namespace, use_namespace)
        if controller_config is None:
            raise RuntimeError("Internal error: controller config is unresolved")

        # Keep the hardware/mux-facing autonomous command stable when switching
        # between direct and downstream-safety modes.
        controller_direct_topic = shared_topic(
            controller_params["cmd_vel_topic"], "controller cmd_vel_topic"
        )
        resolved_controller_direct = _resolved_topic(
            controller_direct_topic, namespace, use_namespace
        )
        if resolved_controller_direct != resolved_final:
            raise RuntimeError(
                "Navigation controller direct output and bringup final output differ. "
                "Switching safety_mode would therefore change the hardware/mux-facing "
                f"topic: {resolved_controller_direct!r} != {resolved_final!r}. "
                "Make the selected controller YAML cmd_vel_topic match "
                "bringup.safety.final_cmd_vel_topic."
            )

    mola_rviz = _as_bool(
        visualization_cfg.get("mola_rviz", False), "bringup.visualization.mola_rviz"
    )
    mola_gui = _as_bool(
        visualization_cfg.get("mola_gui", True), "bringup.visualization.mola_gui"
    )

    navigation_rviz_config: Path | None = None
    # Old viewer-only overrides still work with an uncustomized manager profile.
    # Explicit interface overrides and customized producer settings win.
    navigation_goal_topic = manager_params_base.get("mission_goal_topic", "navigation/goal_pose")
    if navigation_goal_topic == "navigation/goal_pose":
        navigation_goal_topic = visualization_cfg.get("goal_topic", navigation_goal_topic)
    navigation_goal_topic = interfaces_cfg.get("goal_topic", navigation_goal_topic)
    navigation_global_path_topic = manager_params_base.get(
        "global_path_visualization_topic", "navigation/global_path"
    )
    if navigation_global_path_topic == "navigation/global_path":
        navigation_global_path_topic = visualization_cfg.get(
            "global_path_topic", navigation_global_path_topic
        )
    navigation_global_path_topic = interfaces_cfg.get("global_path_topic", navigation_global_path_topic)
    navigation_global_plan_topic = str(interfaces_cfg.get(
        "global_plan_topic", manager_params_base.get(
            "global_plan_topic", controller_params["global_plan_topic"]
        ) if start_global_plan_manager else controller_params["global_plan_topic"]
    )).strip()
    if start_global_plan_manager or navigation_rviz:
        navigation_goal_topic = shared_topic(navigation_goal_topic, "navigation goal topic")
        navigation_global_path_topic = shared_topic(navigation_global_path_topic, "navigation path topic")
    if start_controller or start_global_plan_manager:
        navigation_global_plan_topic = shared_topic(navigation_global_plan_topic, "navigation plan topic")
    if start_controller or navigation_rviz:
        for key in ("start_service", "stop_service"):
            controller_params[key] = shared_topic(
                interfaces_cfg.get(key, controller_params[key]), f"navigation controller {key}"
            )

    controller_feedback = {
        "controller_completion_topic": "completion_topic",
        "terminal_replan_request_topic": "terminal_replan_request_topic",
        "general_replan_request_topic": "general_replan_request_topic",
    }
    feedback_topics = {
        manager_parameter: shared_topic(
            controller_params[controller_parameter] if start_controller else manager_params_base.get(
                manager_parameter, controller_params[controller_parameter]
            ),
            manager_parameter,
        )
        for manager_parameter, controller_parameter in controller_feedback.items()
    } if start_global_plan_manager else {}
    if start_controller and navigation_rviz:
        for key in controller_api.keys() - {
            "start_service", "stop_service", "terminal_replan_request_topic", "general_replan_request_topic"
        }:
            controller_params[key] = shared_topic(controller_params[key], f"navigation controller {key}")

    if navigation_rviz:
        navigation_rviz_config = _resolve_rviz_file(
            package_share, visualization_cfg.get("navigation_rviz_config", "navigation.rviz")
        )

    # Resolve once here because RViz is now owned by this top-level launch.
    if use_sim_time_cfg == "auto":
        rviz_use_sim_time = mode == "sim"
    else:
        rviz_use_sim_time = _as_bool(
            use_sim_time_cfg, "bringup.use_sim_time"
        )

    controller_log = str(logging_cfg.get("controller", "info")).strip().lower()
    collision_log = str(logging_cfg.get("collision_monitor", "info")).strip().lower()
    limiter_log = str(logging_cfg.get("safety_release_limiter", "info")).strip().lower()
    valid_log_levels = {"debug", "info", "warn", "error", "fatal"}
    for name, level in (
        ("controller", controller_log),
        ("collision_monitor", collision_log),
        ("safety_release_limiter", limiter_log),
    ):
        if level not in valid_log_levels:
            raise RuntimeError(f"Invalid log level for {name}: {level!r}")

    actions = []

    if terminal_mode == "separate":
        if (
            runtime_dir is None
            or mola_pgid_file is None
            or planner_pgid_file is None
            or controller_pgid_file is None
            or topic_rate_pgid_file is None
        ):
            raise RuntimeError(
                "Internal error: separate mode runtime state is incomplete"
            )

        actions.append(
            RegisterEventHandler(
                OnShutdown(
                    on_shutdown=[
                        OpaqueFunction(
                            function=_shutdown_external_launches,
                            kwargs={
                                "runtime_dir": runtime_dir,
                                "controller_pgid_file": controller_pgid_file,
                                "planner_pgid_file": planner_pgid_file,
                                "planner_label": planner_label,
                                "mola_pgid_file": mola_pgid_file,
                                "topic_rate_pgid_file": topic_rate_pgid_file,
                            },
                        )
                    ]
                )
            )
        )

        # IMPORTANT:
        # gnome-terminal is commonly implemented as a client talking to an
        # already-running terminal server over D-Bus. On some Ubuntu versions
        # the client process can return immediately even though the graphical
        # terminal and its child command are still alive. If every
        # ExecuteProcess action returns, ROS 2 launch considers this top-level
        # launch complete and immediately begins shutdown.
        #
        # Keep one trivial process owned directly by this launch alive while
        # terminal_mode=separate. Ctrl+C in the original bringup terminal still
        # shuts down this anchor normally, which triggers OnShutdown above and
        # stops controller -> selected planner -> MOLA by their recorded process groups.
        actions.append(
            ExecuteProcess(
                cmd=["bash", "-lc", "exec sleep infinity"],
                output="screen",
                name="navigation_bringup_supervisor_anchor",
            )
        )

    if start_topic_rate_monitor:
        if topic_rate_monitor_config is None:
            raise RuntimeError("Internal error: topic-rate monitor config is unresolved")

        monitor_command = [
            "ros2",
            "run",
            "hsky_self_filtering_ros",
            "topic_rate_monitor.py",
            "--ros-args",
            "--params-file",
            str(topic_rate_monitor_config),
            "-p",
            f"namespace:={namespace if use_namespace else ''}",
        ]

        if terminal_mode == "separate":
            if terminal is None or topic_rate_pgid_file is None:
                raise RuntimeError(
                    "Internal error: topic-rate monitor separate terminal state is incomplete"
                )
            actions.append(
                _terminal_command(
                    "Navigation - Topic Rates",
                    monitor_command,
                    terminal,
                    topic_rate_pgid_file,
                )
            )
        else:
            actions.append(
                ExecuteProcess(
                    cmd=monitor_command,
                    output="screen",
                    name="topic_rate_monitor",
                )
            )

    # ------------------------------------------------------------------
    # Shared planner-independent live-map infrastructure
    # ------------------------------------------------------------------
    # This is intentionally in the top-level launch tree in both terminal
    # modes. Simple A* consumes the conservative live OccupancyGrid.
    # Other map sources are not launched by this package.
    if start_shared_map:
        actions.append(octomap_launch.launch_octomap(
            octomap_config,
            octomap_topics,
            octomap_server_params,
            namespace=namespace if use_namespace else "",
            use_namespaced_tf=use_namespaced_tf,
            use_sim_time=rviz_use_sim_time,
            global_frame=manager_global_frame,
            robot_frame=manager_robot_frame,
            input_topic=shared_octomap_input_topic,
            projected_map_topic=shared_raw_grid_topic,
        ))

        conservative_publish_rate = float(
            conservative_cfg.get("publish_rate_hz", 2.0)
        )
        unknown = conservative_cfg.get("unknown_is_obstacle", True)
        if str(unknown).strip().lower() == "auto":
            conservative_unknown_is_obstacle = mode == "real"
        else:
            conservative_unknown_is_obstacle = _as_bool(
                unknown, "bringup.shared_map.conservative_grid.unknown_is_obstacle"
            )
        if mode == "real" and not conservative_unknown_is_obstacle:
            raise RuntimeError(
                "Real navigation requires bringup.shared_map.conservative_grid."
                "unknown_is_obstacle to be auto or true."
            )
        conservative_max_cells = int(
            conservative_cfg.get("max_grid_cells", 4000000)
        )
        if not (0.0 < conservative_publish_rate <= 20.0):
            raise RuntimeError(
                "bringup.shared_map.conservative_grid.publish_rate_hz "
                "must be in (0, 20]"
            )
        if not (1 <= conservative_max_cells <= 100000000):
            raise RuntimeError(
                "bringup.shared_map.conservative_grid.max_grid_cells "
                "must be in [1, 100000000]"
            )

        actions.append(
            Node(
                package="navigation_demo",
                executable="conservative_occupancy_grid",
                name="conservative_occupancy_grid",
                namespace=namespace if use_namespace else "",
                output="screen",
                parameters=[{
                    "use_sim_time": rviz_use_sim_time,
                    "input_topic": shared_raw_grid_topic,
                    "output_topic": shared_planner_grid_topic,
                    "publish_rate_hz": conservative_publish_rate,
                    "unknown_is_obstacle": conservative_unknown_is_obstacle,
                    "max_grid_cells": conservative_max_cells,
                }],
            )
        )

    # ------------------------------------------------------------------
    # Shared GlobalPlanManager
    # ------------------------------------------------------------------
    # The selected backend supplies paths; the manager owns goal identity, validation,
    # replanning policy and controller handoff.
    if start_global_plan_manager:
        if not selected_planner_service:
            raise RuntimeError(
                "GlobalPlanManager is enabled but no planner service was selected"
            )

        manager_params = dict(manager_params_base)
        manager_params.update({
            "collision_footprint_front": rect.front,
            "collision_footprint_rear": rect.rear,
            "collision_footprint_half_width": rect.half_width,
        })
        manager_params["use_sim_time"] = rviz_use_sim_time
        manager_params["planner_service"] = selected_planner_service
        manager_params["mission_goal_topic"] = navigation_goal_topic
        manager_params["global_plan_topic"] = navigation_global_plan_topic
        manager_params.update(feedback_topics)
        if start_controller and safety_mode == "full" and monitor_replanning:
            manager_params["collision_monitor_cmd_vel_in_topic"] = raw_topic
            manager_params["collision_monitor_cmd_vel_out_topic"] = collision_filtered_topic
            if hold_topic:
                manager_params["collision_monitor_protective_hold_topic"] = hold_topic
        manager_params["global_path_visualization_topic"] = (
            navigation_global_path_topic
        )
        manager_params["require_grid_map"] = True
        manager_params["grid_map_topic"] = shared_planner_grid_topic
        manager_params["grid_map_is_dynamic"] = True

        manager_tf_remaps: list[tuple[str, str]] = []
        if use_namespace and use_namespaced_tf:
            manager_tf_remaps = [
                ("/tf", "tf"),
                ("/tf_static", "tf_static"),
            ]

        actions.append(
            Node(
                package="navigation_demo",
                executable="global_plan_manager",
                name="global_plan_manager",
                namespace=namespace if use_namespace else "",
                output="screen",
                parameters=[manager_params],
                remappings=manager_tf_remaps,
            )
        )

    if start_mola:
        mola_arguments = {
            "mode": mode,
            "config_file": str(mola_config),
            "use_namespace": _launch_bool(use_namespace),
            "namespace": namespace,
            "use_namespaced_tf": _launch_bool(use_namespaced_tf),
            "use_sim_time": mola_use_sim_time,
            "use_rviz": _launch_bool(mola_rviz),
            "use_mola_gui": _launch_bool(mola_gui),
        }
        if start_shared_map:
            mola_arguments["lidar_topic_name"] = shared_octomap_input_topic
        elif "input_cloud_topic" in shared_map_cfg:
            mola_arguments["lidar_topic_name"] = shared_topic(
                shared_map_cfg["input_cloud_topic"], "bringup.shared_map.input_cloud_topic"
            )
        actions.append(
            _subsystem_action(
                terminal_mode,
                "Navigation - MOLA",
                launch_dir / "mola_mapping.launch.py",
                mola_arguments,
                terminal,
                mola_pgid_file,
            )
        )

    if start_planner:
        common_planner_arguments = {
            "mode": mode,
            "namespace": namespace,
            "use_namespace": _launch_bool(use_namespace),
            "use_namespaced_tf": _launch_bool(use_namespaced_tf),
            "use_sim_time": common_use_sim_time,
            "grid_topic": shared_planner_grid_topic,
            "robot_envelope_config_file": str(robot_envelope_config),
        }

        if selected_planner_config is None or selected_planner_launch_file is None:
            raise RuntimeError("Internal error: selected planner files are unresolved")
        planner_arguments = {
            **common_planner_arguments,
            "params_file": str(selected_planner_config),
            "planner_service": selected_planner_service,
        }
        planner_launch_file = selected_planner_launch_file
        planner_launch_package = selected_planner_package

        actions.append(
            _subsystem_action(
                terminal_mode,
                f"Navigation - {planner_label}",
                planner_launch_file,
                planner_arguments,
                terminal,
                planner_pgid_file,
                launch_package=planner_launch_package,
            )
        )

    if start_controller:
        if controller_config is None:
            raise RuntimeError("Internal error: controller config is unresolved")
        controller_arguments = {
            "mode": mode,
            "namespace": namespace,
            "use_namespace": _launch_bool(use_namespace),
            "use_namespaced_tf": _launch_bool(use_namespaced_tf),
            "use_sim_time": common_use_sim_time,
            "config_file": str(controller_config),
            "robot_envelope_config_file": str(robot_envelope_config),
            "controller_backend": controller_backend,
            "global_plan_topic": navigation_global_plan_topic,
            "start_service": controller_params["start_service"],
            "stop_service": controller_params["stop_service"],
            "protective_hold_topic": hold_topic,
            "protective_hold_timeout": hold_timeout,
            "rotation_grid_topic": shared_planner_grid_topic,
            "rotation_footprint_front": str(planning_footprint["front"]),
            "rotation_footprint_rear": str(planning_footprint["rear"]),
            "rotation_footprint_half_width": str(planning_footprint["half_width"]),
            "rotation_occupancy_threshold": str(
                manager_params_base["grid_collision_occupancy_threshold"]
            ),
            "rotation_unknown_is_obstacle": _launch_bool(
                manager_params_base["grid_unknown_is_obstacle"]
            ),
            "enabled_at_startup": _launch_bool(enabled_at_startup),
            "safety_mode": safety_mode,
            "collision_monitor_pointcloud_topic": collision_cloud,
            "collision_monitor_footprint_topic": str(
                safety_cfg.get("collision_monitor_footprint_topic", "")
            ).strip(),
            "raw_cmd_vel_topic": raw_topic,
            "collision_filtered_cmd_vel_topic": collision_filtered_topic,
            "final_cmd_vel_topic": final_topic,
            "log_level": controller_log,
            "collision_monitor_log_level": collision_log,
            "release_limiter_log_level": limiter_log,
        }
        if collision_config is not None:
            controller_arguments["collision_monitor_config"] = str(collision_config)
        if limiter_config is not None:
            controller_arguments["release_limiter_config"] = str(limiter_config)

        if terminal_mode == "single":
            controller_launch = load_python_launch_file_as_module(
                str(launch_dir / "navigation_controller.launch.py")
            )
            actions.extend(controller_launch.launch_navigation_controller(
                controller_arguments, controller_params=controller_params, envelope=envelope
            ))
        else:
            actions.append(
                _subsystem_action(
                    terminal_mode,
                    "Navigation Controller + Safety",
                    launch_dir / "navigation_controller.launch.py",
                    controller_arguments,
                    terminal,
                    controller_pgid_file,
                )
            )

    # ------------------------------------------------------------------
    # Planner-independent operator RViz
    # ------------------------------------------------------------------
    # Keep this in the top-level launch tree (even in terminal_mode=separate).
    # The panel exposes the shared goal, global
    # path display, TF view, obstacle overlays, and Navigation Controller panel.
    if navigation_rviz:
        if navigation_rviz_config is None:
            raise RuntimeError(
                "Internal error: navigation RViz is enabled but its config is unresolved"
            )

        rviz_namespace = namespace if use_namespace else ""
        rviz_remaps: list[tuple[str, str]] = []
        if use_namespace and use_namespaced_tf:
            rviz_remaps.extend([("/tf", "tf"), ("/tf_static", "tf_static")])

        rviz_remaps.extend([
            ("navigation/goal_pose", navigation_goal_topic),
            ("navigation/global_path", navigation_global_path_topic),
            ("robot_envelope/footprint_planning", shared_topic(
                envelope.planning_footprint_topic, "Envelope planning footprint topic")),
        ])
        disabled_displays = set()
        for key, source_topic, default_topic, display_name in (
            ("raw_grid_topic", "navigation/octomap/projected_map_raw", shared_raw_grid_topic, "OctoMap RAW"),
            ("planner_grid_topic", "navigation/octomap/projected_map", shared_planner_grid_topic, "Planner Conservative"),
            ("local_obstacles_topic", "sensors/lidar/fused/points_obstacles", collision_cloud, "02 Obstacle Cloud"),
        ):
            viewer_topic = str(visualization_cfg.get(key, default_topic)).strip()
            if not viewer_topic:
                disabled_displays.add(display_name)
                continue
            viewer_topic = shared_topic(viewer_topic, f"bringup.visualization.{key}")
            if viewer_topic != source_topic:
                rviz_remaps.append((source_topic, viewer_topic))
                if key in {"raw_grid_topic", "planner_grid_topic"}:
                    rviz_remaps.append((f"{source_topic}_updates", f"{viewer_topic}_updates"))
        if disabled_displays:
            navigation_rviz_config = _disable_rviz_displays(navigation_rviz_config, disabled_displays)

        if start_controller:
            rviz_remaps.extend(
                (alias, controller_params[key])
                for key, alias in controller_api.items()
                if key not in {"terminal_replan_request_topic", "general_replan_request_topic"}
                and controller_params[key] != alias
            )
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="navigation_rviz",
                namespace=rviz_namespace,
                output="screen",
                arguments=["-d", str(navigation_rviz_config)],
                parameters=[{"use_sim_time": rviz_use_sim_time}],
                remappings=rviz_remaps,
            )
        )

    print("[navigation_demo bringup] config:", config_file)
    print("[navigation_demo bringup] mode:", mode)
    if mode == "sim":
        print("[navigation_demo bringup] sim_backend:", sim_backend)
    if start_mola:
        print("[navigation_demo bringup] MOLA config:", mola_config)
    print("[navigation_demo bringup] controller backend:", controller_backend)
    print("[navigation_demo bringup] terminal_mode:", terminal_mode.upper())
    if terminal is not None:
        print("[navigation_demo bringup] terminal executable:", terminal)
        print(
            "[navigation_demo bringup] supervisor: ENABLED "
            "(Ctrl+C here stops controller -> planner -> MOLA -> monitoring)"
        )
        print(
            "[navigation_demo bringup] supervisor anchor: ACTIVE "
            "(prevents GNOME Terminal client exit from ending bringup)"
        )
        print(
            "[navigation_demo bringup] terminal child wrapper: SETSID --WAIT"
        )
        print("[navigation_demo bringup] runtime state:", runtime_dir)
    print(
        "[navigation_demo bringup] namespace:",
        f"/{namespace}" if use_namespace else "<none>",
    )
    print(
        "[navigation_demo bringup] components:",
        f"MOLA={'ON' if start_mola else 'OFF'},",
        f"SHARED_MAP={'ON' if start_shared_map else 'OFF'},",
        f"MANAGER={'ON' if start_global_plan_manager else 'OFF'},",
        f"PLANNER={'ON' if start_planner else 'OFF'},",
        f"controller={'ON' if start_controller else 'OFF'},",
        f"RVIZ={'ON' if navigation_rviz else 'OFF'},",
        f"TOPIC_RATE_MONITOR={'ON' if start_topic_rate_monitor else 'OFF'}",
    )
    if start_topic_rate_monitor:
        print(
            "[navigation_demo bringup] topic rate monitor:",
            topic_rate_monitor_config,
            "| terminal=" + ("separate" if terminal_mode == "separate" else "shared"),
        )
    print(
        "[navigation_demo bringup] planner backend:",
        planner_label.upper() if start_planner else "OFF",
    )
    if (start_planner and planner_backend == "state_lattice" and start_shared_map
            and not conservative_unknown_is_obstacle):
        print(
            "[navigation_demo bringup] WARNING: shared converter marks UNKNOWN "
            "cells FREE; State Lattice cannot recover that unknown information. "
            "Set bringup.shared_map.conservative_grid.unknown_is_obstacle=true to block unknown cells."
        )
    if navigation_rviz:
        print("[navigation_demo bringup] navigation RViz:", navigation_rviz_config)
        print(
            "[navigation_demo bringup] RViz 2D Goal Pose ->",
            _resolved_topic(navigation_goal_topic, namespace, use_namespace),
        )
        print(
            "[navigation_demo bringup] RViz global path <-",
            _resolved_topic(
                navigation_global_path_topic, namespace, use_namespace
            ),
        )
        if start_controller:
            print(
                "[navigation_demo bringup] Controller Start / Stop ->",
                _resolved_topic(controller_params["start_service"], namespace, use_namespace),
                _resolved_topic(controller_params["stop_service"], namespace, use_namespace),
            )
        else:
            print(
                "[navigation_demo bringup] RViz controller panel: OFF "
                "(controller process not launched)"
            )
    if start_shared_map:
        print(
            "[navigation_demo bringup] shared raw OctoMap grid:",
            _resolved_topic(shared_raw_grid_topic, namespace, use_namespace),
        )
        print(
            "[navigation_demo bringup] shared conservative planner grid:",
            _resolved_topic(shared_planner_grid_topic, namespace, use_namespace),
        )
        print(
            "[navigation_demo bringup] live-grid unknown policy:",
            "UNKNOWN->OCCUPIED (100)"
            if conservative_unknown_is_obstacle
            else "UNKNOWN->FREE (0)",
        )
    if start_global_plan_manager:
        print(
            "[navigation_demo bringup] GlobalPlanManager planner service ->",
            _resolved_topic(selected_planner_service, namespace, use_namespace),
        )
        print(
            "[navigation_demo bringup] GlobalPlanManager config:",
            global_plan_manager_config,
        )
    if start_controller:
        print("[navigation_demo bringup] safety_mode:", safety_mode.upper())
        if safety_mode == "direct":
            print("[navigation_demo bringup] velocity chain: controller ->", resolved_final)
        elif safety_mode == "limiter":
            print(
                "[navigation_demo bringup] velocity chain: controller -> release limiter ->",
                resolved_final,
            )
        else:
            print(
                "[navigation_demo bringup] velocity chain: controller -> Collision Monitor -> "
                "release limiter ->",
                resolved_final,
            )
        print(
            "[navigation_demo bringup] controller startup:",
            "ENABLED" if enabled_at_startup else "MANUAL/DISABLED",
        )
    else:
        print("[navigation_demo bringup] safety_mode: NOT LAUNCHED")
        print(
            "[navigation_demo bringup] velocity chain: OFF "
            "(controller, Collision Monitor, and release limiter are not started)"
        )
        print("[navigation_demo bringup] controller startup: NOT LAUNCHED")

    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config_file",
                default_value="",
                description=(
                    "Absolute bringup YAML. Empty uses "
                    "navigation_demo/config/navigation_bringup.yaml."
                ),
            ),
            DeclareLaunchArgument(
                "mode",
                default_value=AUTO,
                choices=[AUTO, "real", "sim"],
                description="Optional runtime-mode override.",
            ),
            DeclareLaunchArgument(
                "sim_backend",
                default_value=AUTO,
                choices=[AUTO, "gazebo", "mujoco"],
                description=("Simulator-specific MOLA defaults in mode=sim; "
                             "explicit bringup.configs.mola overrides selection."),
            ),
            DeclareLaunchArgument(
                "planner_backend",
                default_value=AUTO,
                choices=[AUTO, "simple_astar", "state_lattice"],
                description=(
                    "Startup-only planner override; __config__ uses "
                    "bringup.planner.backend from navigation_bringup.yaml."
                ),
            ),
            DeclareLaunchArgument(
                "controller_backend",
                default_value=AUTO,
                choices=[AUTO, "adaptive_pure_pursuit", "nonlinear_pose"],
                description="Override bringup.controller.backend without changing the planner.",
            ),
            DeclareLaunchArgument(
                "terminal_mode",
                default_value=AUTO,
                choices=[AUTO, "single", "separate"],
                description=(
                    "Logging layout override: single keeps all subsystem logs in "
                    "this terminal; separate opens MOLA, the selected planner, and "
                    "Controller + Safety (when enabled) in separate graphical terminal windows."
                ),
            ),
            DeclareLaunchArgument(
                "start_controller",
                default_value=AUTO,
                choices=[AUTO, "true", "false"],
                description=(
                    "Process-level controller override. false means the navigation "
                    "Controller and its Collision Monitor/release-limiter "
                    "chain are not launched at all. __config__ uses "
                    "bringup.start.controller."
                ),
            ),
            DeclareLaunchArgument(
                "safety_mode",
                default_value=AUTO,
                choices=[AUTO, "auto", "direct", "limiter", "full"],
                description=(
                    "Auto selects direct in simulation. Direct = controller only; "
                    "limiter = controller -> release limiter; full = controller -> Collision "
                    "Monitor -> release limiter."
                ),
            ),
            DeclareLaunchArgument(
                "obstacle_cloud_topic", default_value="",
                description="Shared Obstacle Cloud override for Safety and Navigation RViz.",
            ),
            DeclareLaunchArgument(
                "post_fusion_cleanup_config", default_value="",
                description="Obstacle Filter YAML used when the cloud topic is not overridden.",
            ),
            DeclareLaunchArgument(
                "navigation_rviz",
                default_value=AUTO,
                choices=[AUTO, "true", "false"],
                description=(
                    "Override bringup.visualization.navigation_rviz. The shared "
                    "top-level RViz is planner-independent and is used with "
                    "either planner."
                ),
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
