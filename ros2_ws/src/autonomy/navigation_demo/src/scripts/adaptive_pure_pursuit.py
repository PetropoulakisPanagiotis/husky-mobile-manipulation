#!/usr/bin/env python3
"""ROS 2 wrapper shared by the adaptive pursuit and nonlinear pose tracking cores."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math
import time
from typing import Optional

import rclpy
from hsky_common.node_shutdown import run_ros_node, wait_for_final_twist
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.time import Time

from tf2_ros import Buffer, TransformException, TransformListener

from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)

from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float64, String, UInt64

from nav_msgs.msg import Odometry, Path, OccupancyGrid

# Custom msgs #
from navigation_demo.msg import ControllerCompletion, GlobalPlan

from std_srvs.srv import Trigger

from adaptive_pure_pursuit_core import (
    AdaptivePurePursuitCore,
    PursuitConfig,
    CoreStepInput,
    CoreTransition,
    VelocityCommand,
)
from adaptive_pure_pursuit_collision import (
    GridSnapshot, FootprintRectangle, rotation_sweep_clear,
)

from adaptive_pure_pursuit_geometry import (
    PathGeometry,
    PathPoint,
    motion_is_stopped,
    normalize_angle,
    path_quaternion_to_yaw,
    quaternion_is_unset,
    robot_quaternion_to_yaw,
)


@dataclass(frozen=True)
class RosConfig:
    """
    ROS transport, timing, freshness, and frame parameters.
    """

    # Runtime / safety #
    is_sim: bool = False
    enabled_at_startup: bool = False
    fault_requires_restart: bool = True
    require_odometry: bool = True
    publish_zero_when_waiting_for_path: bool = True

    # Topics #
    global_plan_topic: str = "navigation/global_plan"
    odom_topic: str = "platform/odom"
    cmd_vel_topic: str = "navigation_controller/cmd_vel"
    completion_topic: str = "navigation_controller/completion"
    controller_state_topic: str = "navigation_controller/state"
    controller_backend_topic: str = "navigation_controller/backend"
    controller_enabled_topic: str = "navigation_controller/enabled"

    # Tracking diagnostics consumed by RViz and CLI tools. The current error is
    # the exact progress-gated path projection accepted by the controller.
    tracking_error_topic: str = "navigation_controller/tracking_error"
    tracking_error_peak_topic: str = "navigation_controller/tracking_error_peak"
    tracking_error_limit_topic: str = "navigation_controller/tracking_error_limit"
    # Signed physical body-heading error (planned yaw - robot yaw), in radians.
    tracking_yaw_error_topic: str = "navigation_controller/tracking_yaw_error"
    # Maximum absolute physical yaw error accepted during the current plan, rad.
    tracking_yaw_error_peak_topic: str = "navigation_controller/tracking_yaw_error_peak"

    # Operator-facing mode diagnostics for the RViz panel.
    tracking_slowdown_active_topic: str = (
        "navigation_controller/tracking_slowdown_active"
    )
    terminal_recovery_status_topic: str = (
        "navigation_controller/terminal_recovery_status"
    )

    # Volatile event carrying the active plan_id when APP needs a fresh
    # obstacle-aware terminal recovery plan from GlobalPlanManager.
    terminal_replan_request_topic: str = (
        "navigation_controller/terminal_replan_request"
    )
    # Live shared OctoMap-derived grid and manager/A* hard rectangular footprint.
    general_replan_request_topic: str = "navigation_controller/general_replan_request"
    rotation_grid_topic: str = "navigation/octomap/projected_map"
    rotation_grid_max_age: float = 2.5
    rotation_occupancy_threshold: int = 50
    rotation_unknown_is_obstacle: bool = True
    rotation_max_angular_step: float = 0.05
    # Required at launch from shared geometry; 0 rejects direct unconfigured startup.
    rotation_footprint_front: float = 0.0
    rotation_footprint_rear: float = 0.0
    rotation_footprint_half_width: float = 0.0

    # Services #
    start_service: str = "navigation_controller/start"
    stop_service: str = "navigation_controller/stop"

    # Frames #
    base_frame: str = "base_footprint"
    fallback_path_frame: str = "map"  # Simulation fallback if path frame is empty

    # Control timing #
    control_frequency: float = 30.0   # Controller cycles per second
    max_control_gap: float = 0.20     # Max allowed delay between control cycles

    # Diagnostics #
    # Periodic tracking-error console log. 0.0 disables periodic logging while
    # the tracking topics remain available to RViz.
    tracking_error_log_period: float = 1.0

    # Data freshness #
    max_tf_age: float = 0.30          # Max accepted TF age
    odom_timeout: float = 0.40        # Max accepted odometry age
    path_timeout: float = 2.50        # Max accepted path age; 0.0 disables timeout

    # Terminal path timeout behavior #
    ignore_path_timeout_in_terminal_approach: bool = True
    terminal_approach_distance: float = 0.30

    def validate(self, pursuit_config: PursuitConfig) -> None:
        nonempty_topics = {
            "global_plan_topic": self.global_plan_topic,
            "cmd_vel_topic": self.cmd_vel_topic,
            "completion_topic": self.completion_topic,
            "controller_state_topic": self.controller_state_topic,
            "controller_backend_topic": self.controller_backend_topic,
            "controller_enabled_topic": self.controller_enabled_topic,
            "tracking_error_topic": self.tracking_error_topic,
            "tracking_error_peak_topic": self.tracking_error_peak_topic,
            "tracking_error_limit_topic": self.tracking_error_limit_topic,
            "tracking_yaw_error_topic": self.tracking_yaw_error_topic,
            "tracking_yaw_error_peak_topic": self.tracking_yaw_error_peak_topic,
            "tracking_slowdown_active_topic": self.tracking_slowdown_active_topic,
            "terminal_recovery_status_topic": self.terminal_recovery_status_topic,
            "terminal_replan_request_topic": self.terminal_replan_request_topic,
            "general_replan_request_topic": self.general_replan_request_topic,
            "rotation_grid_topic": self.rotation_grid_topic,
            "start_service": self.start_service,
            "stop_service": self.stop_service,
        }
        for name, value in nonempty_topics.items():
            if not value.strip():
                raise ValueError(f"{name} must not be empty")

        for name, frame in {
            "base_frame": self.base_frame,
            "fallback_path_frame": self.fallback_path_frame,
        }.items():
            if not frame.strip():
                raise ValueError(f"{name} must not be empty")
            if frame.startswith("/"):
                raise ValueError(
                    f"{name} must not start with '/'; TF frame IDs are not topics"
                )

        strictly_positive = {
            "control_frequency": self.control_frequency,
            "max_control_gap": self.max_control_gap,
        }
        for name, value in strictly_positive.items():
            if value <= 0.0 or not math.isfinite(value):
                raise ValueError(f"{name} must be finite and greater than zero")

        nonnegative = {
            "max_tf_age": self.max_tf_age,
            "path_timeout": self.path_timeout,
            "terminal_approach_distance": self.terminal_approach_distance,
            "odom_timeout": self.odom_timeout,
            "tracking_error_log_period": self.tracking_error_log_period,
        }
        for name, value in nonnegative.items():
            if value < 0.0 or not math.isfinite(value):
                raise ValueError(f"{name} must be finite and non-negative")

        for value in (
            self.rotation_grid_max_age, self.rotation_max_angular_step,
            self.rotation_footprint_front, self.rotation_footprint_rear,
            self.rotation_footprint_half_width,
        ):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("rotation safety dimensions, step and age must be > 0")
        if (isinstance(self.rotation_occupancy_threshold, bool)
                or not 1 <= self.rotation_occupancy_threshold <= 100):
            raise ValueError("rotation_occupancy_threshold must be 1..100")
        if not isinstance(self.rotation_unknown_is_obstacle, bool):
            raise ValueError("rotation_unknown_is_obstacle must be a bool")
        if self.require_odometry:
            if not self.odom_topic.strip():
                raise ValueError(
                    "odom_topic must not be empty when require_odometry is true"
                )
            if self.odom_timeout <= 0.0:
                raise ValueError(
                    "odom_timeout must be greater than zero when odometry is required"
                )

        if (
            self.ignore_path_timeout_in_terminal_approach
            and self.terminal_approach_distance
            <= pursuit_config.goal_position_tolerance
        ):
            raise ValueError(
                "terminal_approach_distance must be greater than "
                "goal_position_tolerance when "
                "ignore_path_timeout_in_terminal_approach is true"
            )

        if self.control_frequency > 200.0:
            raise ValueError("control_frequency must not exceed 200 Hz")

        nominal_control_period = 1.0 / self.control_frequency
        if self.max_control_gap <= nominal_control_period:
            raise ValueError(
                "max_control_gap must be greater than one nominal control period "
                f"({nominal_control_period:.6f} s)"
            )


class AdaptivePurePursuitNode(Node):
    """
    ROS 2 wrapper shared by both selected tracking controller cores.
    """

    ######################
    # Parameter defaults #
    ######################

    CONFIG_CLASS = PursuitConfig
    CORE_CLASS = AdaptivePurePursuitCore
    BACKEND_ID = "adaptive_pure_pursuit"

    def __init__(self) -> None:
        super().__init__("navigation_controller")

        #################
        # Configuration #
        #################

        # Load ROS and controller parameters #
        self.ros_config, pursuit_config = self._load_configs()

        # Create ROS-independent controller core #
        self.pursuit = self.CORE_CLASS(pursuit_config)

        #################
        # Active path   #
        #################

        # Frame in which the active path exists #
        self._path_frame = ""

        # Timestamp of the currently accepted path #
        self._path_sample_ns: Optional[int] = None

        #################
        # Odometry data #
        #################

        # Latest measured robot velocities #
        self._odom_speed = 0.0
        self._odom_lateral_speed = 0.0
        self._odom_angular_speed = 0.0

        # Timestamp of latest accepted odometry sample #
        self._odom_sample_ns: Optional[int] = None

        #####################
        # Controller timing #
        #####################

        # Previous controller-cycle time #
        self._last_control_ns: Optional[int] = None

        ####################
        # Mission / state  #
        ####################

        # Last published controller state #
        self._last_state = ""

        # IDs of the currently active manager session and plan #
        self._active_session_id: Optional[int] = None
        self._active_plan_id: Optional[int] = None

        # Avoid publishing identical completion feedback repeatedly #
        # feedback_key = (session_id, plan_id, reached)             #
        self._last_completion_feedback: Optional[
            tuple[int, int, bool]
        ] = None

        # Terminal replan requests are repeated at a bounded rate until the
        # manager publishes a new plan. The dedicated event topic is volatile.
        self._last_terminal_replan_request_key: Optional[
            tuple[int, int]
        ] = None
        self._last_terminal_replan_request_steady_ns: Optional[int] = None
        self._last_general_replan_request_key: Optional[tuple[int, int]] = None
        self._last_general_replan_request_steady_ns: Optional[int] = None
        self._rotation_grid: Optional[GridSnapshot] = None
        self._alignment_authorized = False
        self._alignment_blocked = False
        self._alignment_block_reason = ""
        # Independent authorizations: path alignment never authorizes terminal
        # yaw/recovery turns. Every new terminal rotation requires its own
        # measured-stop confirmation and a fresh swept-footprint clearance.
        self._terminal_rotation_authorized = False
        self._terminal_rotation_authorized_kind: Optional[str] = None
        # Retain the last approved heading through bounded stop/braking phases.
        self._terminal_rotation_recent_target_yaw: Optional[float] = None
        self._terminal_rotation_stop_context: Optional[tuple[object, ...]] = None
        self._terminal_rotation_stop_start_s: Optional[float] = None
        self._terminal_rotation_stop_samples = 0
        self._terminal_rotation_stop_last_odom_ns: Optional[int] = None

        # Tracking diagnostics. Peak error is scoped to the currently received
        # GlobalPlan generation and resets whenever a newer plan_id arrives.
        self._tracking_error_peak: Optional[float] = None
        self._tracking_yaw_error_peak: Optional[float] = None
        self._last_tracking_error_log_steady_ns: Optional[int] = None

        self._last_tracking_slowdown_status: Optional[bool] = None
        self._last_terminal_recovery_status: Optional[str] = None


        ###################
        # Safety / faults #
        ###################

        # Is controller currently allowed to move? #
        self._enabled = bool(self.ros_config.enabled_at_startup)

        # Fault that may require explicit START to recover #
        self._latched_fault: Optional[tuple[str, str]] = None

        # Invalid command/core-output fault #
        self._command_invalid_latched = False

        # Used to throttle repeated warnings #
        self._warning_times_ns: dict[str, int] = {}


        #######
        # QoS #
        #######

        # Velocity commands:                                            #
        # only newest command matters, not stored for late subscribers  #
        cmd_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        # State/status:                          #
        # keep latest value for late subscribers #
        state_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )


        ################
        # Publishers   #
        ################

        # Controller velocity output #
        self._cmd_publisher = self.create_publisher(
            Twist,
            self.ros_config.cmd_vel_topic,
            cmd_qos,
        )

        # Goal completion feedback #
        self._completion_publisher = self.create_publisher(
            ControllerCompletion,
            self.ros_config.completion_topic,
            state_qos,
        )

        # Current controller state #
        self._state_publisher = self.create_publisher(
            String,
            self.ros_config.controller_state_topic,
            state_qos,
        )

        # Identity of the active path-tracking backend for RViz and CLI tools.
        self._backend_publisher = self.create_publisher(
            String, self.ros_config.controller_backend_topic, state_qos,
        )

        # Whether controller is enabled #
        self._enabled_publisher = self.create_publisher(
            Bool,
            self.ros_config.controller_enabled_topic,
            state_qos,
        )

        # Dedicated controller->manager terminal-recovery event. Use volatile
        # durability so a stale request is never replayed after a restart.
        self._terminal_replan_request_publisher = self.create_publisher(
            UInt64,
            self.ros_config.terminal_replan_request_topic,
            cmd_qos,
        )
        self._general_replan_request_publisher = self.create_publisher(
            UInt64, self.ros_config.general_replan_request_topic, cmd_qos,
        )

        # Tracking diagnostics are transient-local so an RViz panel opened after
        # navigation starts immediately receives the latest values.
        self._tracking_error_publisher = self.create_publisher(
            Float64,
            self.ros_config.tracking_error_topic,
            state_qos,
        )
        self._tracking_error_peak_publisher = self.create_publisher(
            Float64,
            self.ros_config.tracking_error_peak_topic,
            state_qos,
        )
        self._tracking_error_limit_publisher = self.create_publisher(
            Float64,
            self.ros_config.tracking_error_limit_topic,
            state_qos,
        )
        self._tracking_yaw_error_publisher = self.create_publisher(
            Float64, self.ros_config.tracking_yaw_error_topic, state_qos,
        )
        self._tracking_yaw_error_peak_publisher = self.create_publisher(
            Float64, self.ros_config.tracking_yaw_error_peak_topic, state_qos,
        )

        self._tracking_slowdown_active_publisher = self.create_publisher(
            Bool,
            self.ros_config.tracking_slowdown_active_topic,
            state_qos,
        )
        self._terminal_recovery_status_publisher = self.create_publisher(
            String,
            self.ros_config.terminal_recovery_status_topic,
            state_qos,
        )


        ############
        # Services #
        ############

        if self.resolve_service_name(self.ros_config.start_service) == self.resolve_service_name(
            self.ros_config.stop_service
        ):
            raise ValueError("Navigation controller Start and Stop must use distinct services")

        # Manually enable controller #
        self._start_service = self.create_service(
            Trigger,
            self.ros_config.start_service,
            self._start_callback,
        )

        # Manually stop controller #
        self._stop_service = self.create_service(
            Trigger,
            self.ros_config.stop_service,
            self._stop_callback,
        )


        #########################
        # Path subscription QoS #
        #########################

        # Keep newest plan and replay it to a late subscriber #
        path_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )


        #################
        # Subscribers   #
        #################

        # Global plan from GlobalPlanManager #
        self._global_plan_subscription = self.create_subscription(
            GlobalPlan,
            self.ros_config.global_plan_topic,
            self._global_plan_callback,
            path_qos,
        )

        # Shared live grid (the same authoritative OctoMap-derived topic as
        # GlobalPlanManager). Volatile/reliable, matching conservative grid QoS.
        self._rotation_grid_subscription = self.create_subscription(
            OccupancyGrid, self.ros_config.rotation_grid_topic,
            self._rotation_grid_callback, cmd_qos,
        )

        # Robot velocity feedback #
        self._odom_subscription = None

        if self.ros_config.odom_topic.strip():
            self._odom_subscription = self.create_subscription(
                Odometry,
                self.ros_config.odom_topic,
                self._odom_callback,
                qos_profile_sensor_data,
            )


        #######
        # TF2 #
        #######
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(
            self._tf_buffer,
            self,
        )


        ####################
        # Controller timer #
        ####################

        # Run control loop at configured frequency #
        self._timer = self.create_timer(
            1.0 / self.ros_config.control_frequency,
            self._control_cycle,
        )

        #################
        # Initial state #
        #################

        self._publish_backend()
        self._publish_goal_reached(False)
        self._publish_enabled()
        self._reset_tracking_error_metrics()
        self._publish_tracking_error_limit()
        self._publish_operator_mode_status(force=True)
        self._set_state("WAITING_FOR_PATH" if self._enabled else "DISABLED")


        ################
        # Startup log  #
        ################

        profile = (
            "simulation"
            if self.ros_config.is_sim
            else "real robot"
        )

        self.get_logger().info(
            "Navigation controller [%s] ready (%s): global_plan='%s', odom='%s', "
            "cmd='%s', base_frame='%s', enabled=%s, path_timeout=%.3f s"
            % (
                self.BACKEND_ID,
                profile,
                self.ros_config.global_plan_topic,
                self.ros_config.odom_topic,
                self.ros_config.cmd_vel_topic,
                self.ros_config.base_frame,
                self._enabled,
                self.ros_config.path_timeout,
            )
        )
        self.get_logger().info(
            "Terminal recovery replan event: '%s' (std_msgs/UInt64 plan_id)"
            % self.ros_config.terminal_replan_request_topic
        )
        self.get_logger().info(
            "Tracking diagnostics: current='%s', peak='%s', limit='%s', "
            "log_period=%.3f s"
            % (
                self.ros_config.tracking_error_topic,
                self.ros_config.tracking_error_peak_topic,
                self.ros_config.tracking_error_limit_topic,
                self.ros_config.tracking_error_log_period,
            )
        )

    ###########
    # Helpers #
    ###########
    def _load_configs(self) -> tuple[RosConfig, PursuitConfig]:
        ros_defaults = asdict(RosConfig())
        pursuit_defaults = asdict(self.CONFIG_CLASS())
        startup_only = ParameterDescriptor(
            read_only=True,
            description="Loaded at startup. Restart the controller to change this parameter.",
        )
        values = {
            name: self.declare_parameter(name, default, startup_only).value
            for name, default in (ros_defaults | pursuit_defaults).items()
        }
        ros_config = RosConfig(
            **{name: values[name] for name in ros_defaults}
        )
        pursuit_config = self.CONFIG_CLASS(
            **{name: values[name] for name in pursuit_defaults}
        )

        # Validate #
        pursuit_config.validate()
        ros_config.validate(pursuit_config)

        return ros_config, pursuit_config

    @staticmethod
    def _steady_now_ns() -> int:
        return time.monotonic_ns()

    def _lookup_robot_pose(
        self,
        now_ns: int,
        *,
        path_frame: Optional[str] = None,
        fault_on_failure: bool = True,
    ) -> Optional[tuple[float, float, float]]:
        target_frame = self._path_frame if path_frame is None else path_frame

        try:
            transform = self._tf_buffer.lookup_transform(
                target_frame,
                self.ros_config.base_frame,
                Time(),
            )
        except TransformException as exception:
            message = (
                "Cannot transform %s -> %s: %s"
                % (
                    self.ros_config.base_frame,
                    target_frame,
                    exception,
                )
            )
            if fault_on_failure:
                self._fault_stop("TF_UNAVAILABLE", message)
            else:
                self._warn_throttled("initial_direction_tf_unavailable", message)
            return None

        stamp_ns = Time.from_msg(transform.header.stamp).nanoseconds
        if stamp_ns <= 0 and not self.ros_config.is_sim:
            message = "Rejecting zero-stamped robot TF on real hardware"
            if fault_on_failure:
                self._fault_stop("TF_INVALID_STAMP", message)
            else:
                self._warn_throttled("initial_direction_tf_invalid_stamp", message)
            return None

        transform_age = (now_ns - stamp_ns) * 1.0e-9
        if (
            self.ros_config.max_tf_age > 0.0
            and stamp_ns > 0
            and now_ns > 0
            and (
                transform_age < 0.0
                or transform_age > self.ros_config.max_tf_age
            )
        ):
            message = (
                "Robot transform age is %.3f s (allowed range 0..%.3f s)"
                % (
                    transform_age,
                    self.ros_config.max_tf_age,
                )
            )
            if fault_on_failure:
                self._fault_stop("TF_STALE", message)
            else:
                self._warn_throttled("initial_direction_tf_stale", message)
            return None

        translation = transform.transform.translation
        rotation = transform.transform.rotation

        if not all(
            math.isfinite(value) for value in (translation.x, translation.y)
        ):
            message = "Robot transform has a non-finite x/y translation"
            if fault_on_failure:
                self._fault_stop("TF_INVALID", message)
            else:
                self._warn_throttled("initial_direction_tf_invalid_xy", message)
            return None

        # Robot TF may contain roll/pitch. APP is an SE(2) controller, so
        # validate the quaternion itself and project only its yaw component.
        yaw = robot_quaternion_to_yaw(
            rotation.x,
            rotation.y,
            rotation.z,
            rotation.w,
        )
        if yaw is None:
            message = "Robot transform has a malformed or non-unit quaternion"
            if fault_on_failure:
                self._fault_stop("TF_INVALID", message)
            else:
                self._warn_throttled("initial_direction_tf_invalid_yaw", message)
            return None

        return translation.x, translation.y, yaw

    def _publish_tracking_error_limit(self) -> None:
        """Publish the configured hard path-deviation limit."""
        message = Float64()
        message.data = float(self.pursuit.config.max_path_deviation)
        self._tracking_error_limit_publisher.publish(message)

    def _publish_operator_mode_status(self, force: bool = False) -> None:
        """Publish slowdown/recovery status when the core value changes."""
        slowdown_active = self.pursuit.tracking_error_slowdown_active
        recovery_status = self.pursuit.terminal_recovery_status

        if force or slowdown_active != self._last_tracking_slowdown_status:
            slowdown_message = Bool()
            slowdown_message.data = slowdown_active
            self._tracking_slowdown_active_publisher.publish(slowdown_message)
            self._last_tracking_slowdown_status = slowdown_active

        if force or recovery_status != self._last_terminal_recovery_status:
            recovery_message = String()
            recovery_message.data = recovery_status
            self._terminal_recovery_status_publisher.publish(recovery_message)
            self._last_terminal_recovery_status = recovery_status

    def _reset_tracking_error_metrics(self) -> None:
        """Reset current/peak tracking diagnostics for a new plan generation."""
        self._tracking_error_peak = None
        self._tracking_yaw_error_peak = None
        self._last_tracking_error_log_steady_ns = None

        current_message = Float64()
        current_message.data = float("nan")
        self._tracking_error_publisher.publish(current_message)

        peak_message = Float64()
        peak_message.data = float("nan")
        self._tracking_error_peak_publisher.publish(peak_message)
        self._publish_tracking_yaw_metrics(None)

    def _publish_tracking_error_metrics(
        self,
        current_error: Optional[float],
    ) -> None:
        """Publish accepted gated error, its per-plan peak, and hard limit."""
        current_message = Float64()

        if current_error is None or not math.isfinite(current_error):
            current_message.data = float("nan")
        else:
            current_message.data = float(current_error)
            if (
                self._tracking_error_peak is None
                or current_error > self._tracking_error_peak
            ):
                self._tracking_error_peak = float(current_error)

        self._tracking_error_publisher.publish(current_message)

        peak_message = Float64()
        peak_message.data = (
            float(self._tracking_error_peak)
            if self._tracking_error_peak is not None
            else float("nan")
        )
        self._tracking_error_peak_publisher.publish(peak_message)

    def _publish_tracking_yaw_metrics(self, yaw_error: Optional[float]) -> None:
        """Publish signed current and per-plan maximum absolute yaw error (radians).

        NaN indicates no trusted XY projection with explicit waypoint yaw.
        Keep the peak until the next plan ID, as with XY tracking error.
        """
        current_message = Float64()
        valid = yaw_error is not None and math.isfinite(yaw_error)
        current_message.data = float(yaw_error) if valid else float("nan")
        if valid:
            absolute_error = abs(float(yaw_error))
            if (self._tracking_yaw_error_peak is None
                    or absolute_error > self._tracking_yaw_error_peak):
                self._tracking_yaw_error_peak = absolute_error
        self._tracking_yaw_error_publisher.publish(current_message)

        peak_message = Float64()
        peak_message.data = (
            float(self._tracking_yaw_error_peak)
            if self._tracking_yaw_error_peak is not None else float("nan")
        )
        self._tracking_yaw_error_peak_publisher.publish(peak_message)

    def _maybe_log_tracking_error(
        self,
        current_error: Optional[float],
        steady_now_ns: int,
        controller_state: str,
    ) -> None:
        """Periodically log current/peak/limit tracking error."""
        period = self.ros_config.tracking_error_log_period
        if (
            period <= 0.0
            or current_error is None
            or not math.isfinite(current_error)
        ):
            return

        if (
            self._last_tracking_error_log_steady_ns is not None
            and steady_now_ns - self._last_tracking_error_log_steady_ns
            < int(period * 1.0e9)
        ):
            return

        self._last_tracking_error_log_steady_ns = steady_now_ns

        peak = (
            self._tracking_error_peak
            if self._tracking_error_peak is not None
            else current_error
        )
        limit = self.pursuit.config.max_path_deviation
        percent = (
            100.0 * current_error / limit
            if limit > 0.0
            else float("nan")
        )

        self.get_logger().info(
            "Tracking error: current=%.3f m, peak(plan)=%.3f m, "
            "limit=%.3f m (current %.1f%%), state=%s"
            % (
                current_error,
                peak,
                limit,
                percent,
                controller_state,
            )
        )

    def _compute_final_goal_error(
        self,
        robot_x: float,
        robot_y: float,
        robot_yaw: float,
    ) -> Optional[tuple[float, float, float, float]]:
        """Compute (dx, dy, XY norm, signed yaw) in the active plan frame.

        The input must be the robot's validated TF pose in that same frame.
        No new TF lookup is made here, so a control-cycle completion uses the
        *identical pose sample* on which the core decided GOAL_REACHED.
        """
        path = self.pursuit.path
        if path is not None:
            goal_x, goal_y, goal_yaw = (
                path.points[-1].x,
                path.points[-1].y,
                path.goal_yaw,
            )
        else:
            goal_only = self.pursuit.goal_only_target
            if goal_only is None or goal_only.yaw is None:
                return None
            goal_x, goal_y, goal_yaw = (
                goal_only.x,
                goal_only.y,
                goal_only.yaw,
            )

        dx = goal_x - robot_x
        dy = goal_y - robot_y
        xy_error = math.hypot(dx, dy)
        yaw_error = normalize_angle(goal_yaw - robot_yaw)
        if not all(math.isfinite(v) for v in (dx, dy, xy_error, yaw_error)):
            return None
        return dx, dy, xy_error, yaw_error

    def _log_final_goal_error(
        self, error: tuple[float, float, float, float]
    ) -> None:
        """Log exactly the final errors sent in ControllerCompletion."""
        dx, dy, xy_error, yaw_error = error
        self.get_logger().info(
            "Goal reached: final error "
            "xy=%.4f m (dx=%+.4f m, dy=%+.4f m), "
            "yaw=%+.4f rad (%+.2f deg)"
            % (xy_error, dx, dy, yaw_error, math.degrees(yaw_error))
        )

    def _control_dt(
        self,
        now_ns: int,
    ) -> tuple[float, Optional[float]]:
        """
        Return a bounded dt for controller math and the real control-loop gap.

        Small timer jitter uses the real elapsed time. Larger delays are clipped
        so rate limiters and progress estimation cannot make a large one-cycle jump.
        The unclipped raw_dt is kept for the control-loop overrun watchdog.
        """

        nominal_dt = 1.0 / self.ros_config.control_frequency
        raw_dt: Optional[float] = None

        if self._last_control_ns is None:
            dt = nominal_dt
        else:
            raw_dt = (now_ns - self._last_control_ns) * 1.0e-9
            dt = raw_dt
            if dt <= 0.0 or not math.isfinite(dt):
                dt = nominal_dt

            # Math of the controller do not jump a lot #
            dt = min(dt, 2.0 * nominal_dt)

        self._last_control_ns = now_ns

        return dt, raw_dt

    def _current_velocity(
        self,
        now_ns: int,
    ) -> tuple[float, float, float, bool]:
        # lin_speed, lat_speed, ang_speed, odom_valid #

        if self._odom_sample_ns is None:
            return (
                self.pursuit.last_linear_command,
                0.0,
                self.pursuit.last_angular_command,
                False,
            )

        age = (now_ns - self._odom_sample_ns) * 1.0e-9
        valid = age >= 0.0 and (self.ros_config.odom_timeout <= 0.0 or age <= self.ros_config.odom_timeout)
        if not valid:
            return (
                self.pursuit.last_linear_command,
                0.0,
                self.pursuit.last_angular_command,
                False,
            )

        return (
            self._odom_speed,
            self._odom_lateral_speed,
            self._odom_angular_speed,
            True,
        )

    def _publish_velocity(self, velocity: VelocityCommand) -> bool:
        if self._command_invalid_latched:
            self._publish_exact_zero()
            return False

        if not all(math.isfinite(value) for value in (velocity.linear, velocity.angular)):
            self._latch_command_invalid("Controller core returned a non-finite velocity command")
            return False

        command = Twist()
        command.linear.x = velocity.linear
        command.angular.z = velocity.angular

        self._cmd_publisher.publish(command)

        return True

    def _publish_velocity_unguarded(self, velocity: VelocityCommand) -> None:
        """
        Publish an already-validated safety command while a fault is latched.
        """
        command = Twist()
        command.linear.x = velocity.linear
        command.angular.z = velocity.angular

        self._cmd_publisher.publish(command)

    def _publish_exact_zero(self) -> None:

        # Update state of controller and get zero command #
        velocity = self.pursuit.force_zero()

        command = Twist()
        command.linear.x = velocity.linear
        command.angular.z = velocity.angular

        self._cmd_publisher.publish(command)

    def _latch_command_invalid(self, message: str) -> None:
        """
        Fail closed after invalid controller output or internal numeric failure.

        Aborts the current motion state, clears transient goal/alignment/stop
        evidence, but keeps the installed path available for a later restart.

        Publishes an exact zero velocity, reports goal_reached=False, disables
        the controller, and latches COMMAND_INVALID until an explicit successful
        START clears the fault.
        """
        first_fault = not self._command_invalid_latched

        self._command_invalid_latched = True
        velocity = self.pursuit.abort_motion()

        self._publish_velocity_unguarded(velocity)
        self._publish_goal_reached(False)
        self._publish_operator_mode_status()

        if self._enabled:
            self._enabled = False
            self._publish_enabled()

        self._set_state("COMMAND_INVALID")

        if first_fault:
            self.get_logger().error(f"COMMAND_INVALID latched; exact zero published: {message}")
        else:
            self._warn_throttled("COMMAND_INVALID", message)

    def _latch_restart_required_fault(
        self,
        state: str,
        message: str,
    ) -> None:
        """
        Persist a runtime fault and disable the controller when configured.

        This helper does not stop motion or publish zero by itself. The caller
        must perform the safety stop first. When fault_requires_restart is true,
        the fault state/reason is stored and motion remains disabled until an
        explicit successful START clears the latch.
        """
        if not self.ros_config.fault_requires_restart:
            return

        self._latched_fault = (state, message)
        if self._enabled:
            self._enabled = False
            self._publish_enabled()

    def _fault_stop(self, state: str, message: str) -> None:
        """
        Stop safely because of a runtime fault.

        Aborts the current motion state while retaining the installed target,
        publishes an exact zero velocity, invalidates goal completion, and
        reports the requested fault state. If fault_requires_restart is enabled,
        the fault is also latched and the controller is disabled until START.
        """

        velocity = self.pursuit.abort_motion()

        self._publish_velocity_unguarded(velocity)
        self._publish_goal_reached(False)
        self._publish_operator_mode_status()

        # Controller already stopped #
        self._latch_restart_required_fault(state, message)
        self._set_state(state)

        self._warn_throttled(state, message)

    def _force_restart_fault_stop(
        self,
        state: str,
        message: str,
    ) -> None:
        """
        Perform a mandatory latched safety stop.

        Aborts the current motion state while retaining the installed target,
        publishes an exact zero velocity, reports goal_reached=False, disables
        the controller, and always latches the fault regardless of the
        fault_requires_restart configuration.

        Used for faults where automatic recovery is not allowed.
        """
        velocity = self.pursuit.abort_motion()
        self._publish_velocity_unguarded(velocity)
        self._publish_goal_reached(False)
        self._publish_operator_mode_status()
        self._latched_fault = (state, message)

        if self._enabled:
            self._enabled = False
            self._publish_enabled()

        self._set_state(state)
        self._warn_throttled(state, message)

    def publish_final_stop(self) -> None:
        self._publish_exact_zero()
        wait_for_final_twist(self, self._cmd_publisher)

    def _publish_goal_reached(
        self,
        reached: bool,
        robot_pose: Optional[tuple[float, float, float]] = None,
    ) -> bool:
        """Publish an identity-linked completion *on change*, with final evidence.

        On a normal control cycle robot_pose is the same validated plan-frame TF
        sample used by PursuitCore.step(). For a retained-completion notification
        coming from a plan/stop callback, obtain a fresh TF sample instead.

        A positive completion is prohibited if its final errors cannot be
        measured or if they violate the controller's strict final tolerances.
        """
        if reached and self._command_invalid_latched:
            reached = False

        session_id = self._active_session_id or 0
        plan_id = self._active_plan_id or 0
        feedback_key = (session_id, plan_id, reached)
        if self._last_completion_feedback == feedback_key:
            return True

        final_error: Optional[tuple[float, float, float, float]] = None
        if reached:
            # No valid plan identity means no authoritative completion.
            if session_id == 0 or plan_id == 0:
                self._force_restart_fault_stop(
                    "GOAL_VERIFICATION_FAILED",
                    "GOAL_REACHED was requested without a valid session/plan ID",
                )
                return False

            if robot_pose is None:
                robot_pose = self._lookup_robot_pose(
                    self.get_clock().now().nanoseconds,
                    fault_on_failure=False,
                )
            if robot_pose is not None:
                final_error = self._compute_final_goal_error(*robot_pose)

            if final_error is None:
                self._force_restart_fault_stop(
                    "GOAL_VERIFICATION_FAILED",
                    "GOAL_REACHED has no fresh, finite, plan-frame final-error measurement",
                )
                return False

            _, _, xy_error, yaw_error = final_error
            config = self.pursuit.config
            if (
                xy_error > config.goal_position_tolerance
                or (config.rotate_to_goal and abs(yaw_error) > config.goal_yaw_tolerance)
            ):
                self._force_restart_fault_stop(
                    "GOAL_VERIFICATION_FAILED",
                    "GOAL_REACHED violated strict final tolerances: "
                    "XY %.4f/%.4f m, |yaw| %.4f/%.4f rad"
                    % (
                        xy_error, config.goal_position_tolerance,
                        abs(yaw_error), config.goal_yaw_tolerance,
                    ),
                )
                return False

        # Remember the event key only after validation. The publisher retains
        # its last sample through transient-local QoS while this node is alive.
        message = ControllerCompletion()
        message.session_id = int(session_id)
        message.plan_id = int(plan_id)
        message.goal_reached = reached
        message.final_error_valid = final_error is not None
        message.xy_error_m = final_error[2] if final_error is not None else float("nan")
        message.yaw_error_rad = final_error[3] if final_error is not None else float("nan")

        self._completion_publisher.publish(message)
        self._last_completion_feedback = feedback_key
        if final_error is not None:
            self._log_final_goal_error(final_error)
        return True

    def _rotation_grid_callback(self, msg: OccupancyGrid) -> None:
        """Keep an immutable grid snapshot; never block the 30-Hz loop on a service."""
        q = msg.info.origin.orientation
        yaw = path_quaternion_to_yaw(q.x, q.y, q.z, q.w)
        frame = msg.header.frame_id.strip()
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        width, height = int(msg.info.width), int(msg.info.height)
        if (not frame or not stamp or yaw is None or width < 1 or height < 1
                or width * height != len(msg.data)
                or not math.isfinite(msg.info.resolution)
                or msg.info.resolution <= 0):
            self._rotation_grid = None  # Fail closed on malformed updates
            self._warn_throttled("rotation_bad_grid", "Rejected malformed rotation safety grid")
            return
        self._rotation_grid = GridSnapshot(
            frame, stamp, width, height, float(msg.info.resolution),
            float(msg.info.origin.position.x), float(msg.info.origin.position.y),
            yaw, msg.data,
        )

    def _rotation_sweep_safe(
        self, robot_pose: tuple[float, float, float], target_yaw: float,
        now_ns: int,
    ) -> tuple[bool, str]:
        grid = self._rotation_grid
        if grid is None:
            return False, "No valid live occupancy grid"
        age = (now_ns - grid.stamp_ns) * 1e-9
        if age < 0 or age > self.ros_config.rotation_grid_max_age:
            return False, f"Live occupancy grid is stale (age={age:.2f}s)"
        if grid.frame == self._path_frame:
            x, y, yaw = robot_pose
        else:
            # Get *the same robot* in the grid frame, not the path frame.
            grid_pose = self._lookup_robot_pose(
                now_ns, path_frame=grid.frame, fault_on_failure=False,
            )
            if grid_pose is None:
                return False, "Robot TF unavailable in live grid frame"
            x, y, yaw = grid_pose
            target_yaw = normalize_angle(yaw + normalize_angle(target_yaw - robot_pose[2]))
        clear = rotation_sweep_clear(
            grid,
            FootprintRectangle(
                self.ros_config.rotation_footprint_front,
                self.ros_config.rotation_footprint_rear,
                self.ros_config.rotation_footprint_half_width,
            ), x, y, yaw, target_yaw,
            occupancy_threshold=self.ros_config.rotation_occupancy_threshold,
            unknown_is_obstacle=self.ros_config.rotation_unknown_is_obstacle,
            max_rotation_step=self.ros_config.rotation_max_angular_step,
        )
        return (True, "clear") if clear else (False, "Footprint rotation sweep blocked/unknown/outside grid")

    def _publish_general_replan_request(self, reason: str = "") -> None:
        if self._active_session_id is None or self._active_plan_id is None:
            return
        key = (self._active_session_id, self._active_plan_id)
        now_ns = self._steady_now_ns()
        if (key == self._last_general_replan_request_key and
                self._last_general_replan_request_steady_ns is not None and
                now_ns - self._last_general_replan_request_steady_ns < int(1e9)):
            return
        msg = UInt64()
        msg.data = int(self._active_plan_id)
        self._general_replan_request_publisher.publish(msg)
        self._last_general_replan_request_key = key
        self._last_general_replan_request_steady_ns = now_ns
        self.get_logger().warning(
            f"Requested general replan for plan {key}: "
            f"{reason or self._alignment_block_reason}"
        )

    def _reset_terminal_rotation_authorization(
        self, *, preserve_braking_target: bool = False,
    ) -> None:
        """Discard clearance and old stop evidence (and usually turn target)."""
        self._terminal_rotation_authorized = False
        self._terminal_rotation_authorized_kind = None
        if not preserve_braking_target:
            self._terminal_rotation_recent_target_yaw = None
        self._terminal_rotation_stop_context = None
        self._terminal_rotation_stop_start_s = None
        self._terminal_rotation_stop_samples = 0
        self._terminal_rotation_stop_last_odom_ns = None

    def _terminal_rotation_sweep_safe(
        self, robot_pose: tuple[float, float, float], target_yaw: float,
        now_ns: int, measured_omega: float, commanded_omega: float,
    ) -> tuple[bool, str]:
        """Check planned turn plus conservatively estimated angular stopping.

        The stopping margin is a guard against rotation-command slew/overshoot,
        not a substitute for hardware braking validation or Collision Monitor.
        """
        safe, reason = self._rotation_sweep_safe(robot_pose, target_yaw, now_ns)
        if not safe:
            return safe, reason

        deceleration = self.pursuit.config.max_angular_acceleration
        for omega in (measured_omega, commanded_omega):
            if abs(omega) <= 1e-5:
                continue
            # Check where the robot could coast while the command stops. A
            # The configured command-loop gap adds a bounded latency margin.
            # The physical deceleration must be validated on the real robot.
            stopping_angle = math.copysign(
                omega * omega / (2.0 * deceleration)
                + abs(omega) * self.ros_config.max_control_gap
                + self.ros_config.rotation_max_angular_step,
                omega,
            )
            safe, reason = self._rotation_sweep_safe(
                robot_pose,
                normalize_angle(robot_pose[2] + stopping_angle),
                now_ns,
            )
            if not safe:
                return False, f"Predicted angular braking sweep: {reason}"
        return True, "clear"

    def _terminal_rotation_stop_confirmed(
        self, data: CoreStepInput, rotation_kind: str,
    ) -> bool:
        """Require a fresh, measured standstill for this rotation episode.

        Stop samples here are independent of the core's cusp/recovery stop
        evidence; checking goal yaw must not reset an active recovery context.
        """
        context = (rotation_kind, self._active_session_id, self._active_plan_id)
        if self._terminal_rotation_stop_context != context:
            self._reset_terminal_rotation_authorization()
            self._terminal_rotation_stop_context = context

        cfg = self.pursuit.config
        stopped = (
            data.odometry_valid
            and data.odom_sample_ns is not None
            and motion_is_stopped(
                data.measured_forward_speed,
                data.measured_lateral_speed,
                data.measured_angular_speed,
                self.pursuit.last_linear_command,
                self.pursuit.last_angular_command,
                min(cfg.cusp_speed_tolerance, cfg.goal_stop_speed_tolerance),
                min(cfg.cusp_angular_speed_tolerance, cfg.goal_stop_angular_speed_tolerance),
            )
        )
        if not stopped:
            self._terminal_rotation_stop_start_s = None
            self._terminal_rotation_stop_samples = 0
            self._terminal_rotation_stop_last_odom_ns = None
            return False

        sample_ns = data.odom_sample_ns
        previous_ns = self._terminal_rotation_stop_last_odom_ns
        if previous_ns is None or sample_ns > previous_ns:
            if self._terminal_rotation_stop_start_s is None:
                self._terminal_rotation_stop_start_s = data.now_steady_s
            self._terminal_rotation_stop_last_odom_ns = sample_ns
            self._terminal_rotation_stop_samples += 1

        dwell = (
            data.now_steady_s - self._terminal_rotation_stop_start_s
            if self._terminal_rotation_stop_start_s is not None else 0.0
        )
        return (
            self._terminal_rotation_stop_samples
            >= max(cfg.direction_change_min_odom_samples,
                   cfg.terminal_position_recovery_min_odom_samples)
            and dwell >= max(cfg.direction_change_stop_dwell_time,
                             cfg.terminal_position_recovery_stop_dwell_time)
        )

    def _block_alignment(self, reason: str) -> None:
        # Unexpected/unsafe rotation: exact zero has priority over slew-limited
        # rotation. Do not attempt autonomous recovery on this generation.
        self._alignment_authorized = False
        self._reset_terminal_rotation_authorization()
        self._alignment_blocked = True
        self._alignment_block_reason = reason
        self.pursuit.force_zero()
        self._publish_exact_zero()
        self._set_state("ALIGNMENT_BLOCKED_WAITING_FOR_REPLAN")
        self._warn_throttled("alignment_blocked", reason)

    def _publish_terminal_replan_request(self) -> None:
        """
        Request a fresh manager/planner plan for the currently active plan generation.

        The message carries only plan_id because the dedicated topic defines the
        event semantics. GlobalPlanManager accepts it only when it matches its
        current active plan. Re-publish at most once per second so a request is
        not lost merely because the planner was already busy.
        """
        if (
            self._active_session_id is None
            or self._active_plan_id is None
            or self._active_plan_id <= 0
        ):
            self._warn_throttled(
                "terminal_replan_without_active_plan",
                "Terminal recovery requested without an active manager plan_id; "
                "holding zero but cannot correlate a replan request",
            )
            return

        key = (
            self._active_session_id,
            self._active_plan_id,
        )
        now_ns = self._steady_now_ns()

        if (
            self._last_terminal_replan_request_key == key
            and self._last_terminal_replan_request_steady_ns is not None
            and now_ns - self._last_terminal_replan_request_steady_ns
            < int(1.0e9)
        ):
            return

        message = UInt64()
        message.data = int(self._active_plan_id)
        self._terminal_replan_request_publisher.publish(message)

        self._last_terminal_replan_request_key = key
        self._last_terminal_replan_request_steady_ns = now_ns

        self.get_logger().warning(
            "Requested GlobalPlanManager terminal recovery replan for "
            "session=%d plan_id=%d"
            % (
                self._active_session_id,
                self._active_plan_id,
            )
        )

    # Selected algorithm, independent of ROS node name.
    def _publish_backend(self) -> None:
        message = String()
        message.data = self.BACKEND_ID
        self._backend_publisher.publish(message)

    # Controller is running #
    def _publish_enabled(self) -> None:
        message = Bool()
        message.data = self._enabled
        self._enabled_publisher.publish(message)

    def _warn_throttled(
        self,
        key: str,
        message: str,
        period_seconds: float = 2.0,
    ) -> None:
        now_ns = self._steady_now_ns()
        previous_ns = self._warning_times_ns.get(key)

        # Publish warn #
        if (previous_ns is None or now_ns - previous_ns >= int(period_seconds * 1.0e9)):
            self._warning_times_ns[key] = now_ns
            self.get_logger().warning(message)

    # Set and publish state #
    def _set_state(self, state: str) -> None:
        # Protect #
        if self._command_invalid_latched and state != "COMMAND_INVALID":
            return
        if self._latched_fault is not None and state != self._latched_fault[0]:
            return

        # Do nothing #
        if self._last_state == state:
            return

        self._last_state = state
        message = String()
        message.data = state

        self._state_publisher.publish(message)
        self.get_logger().info(f"Controller state: {state}")

    def _hold_for_plan(self, reason: str) -> None:
        self._path_frame = ""
        self._path_sample_ns = None

        command = self.pursuit.clear_target()

        self._publish_velocity(command)
        self._publish_goal_reached(False)
        self._publish_operator_mode_status()

        self._set_state("BLOCKED_WAITING_FOR_PLAN")
        self._warn_throttled("blocked_waiting_for_plan", reason)

    def _reject_path(self, reason: str) -> None:
        self._path_frame = ""
        self._path_sample_ns = None

        command = self.pursuit.clear_target()

        self._latch_restart_required_fault("PATH_REJECTED", reason)
        self._publish_velocity(command)
        self._publish_goal_reached(False)
        self._publish_operator_mode_status()

        self._set_state("PATH_REJECTED")
        self.get_logger().error(reason)

    # Controller result to ROS #
    def _apply_core_transition(
        self,
        transition: CoreTransition,
        robot_pose: Optional[tuple[float, float, float]] = None,
    ) -> None:

        # Fault occur #
        if transition.fault_code is not None:
            self._fault_stop(
                transition.fault_code,
                transition.reason or transition.fault_code,
            )
            return

        # Publish vel #
        if transition.command is not None:
            if not self._publish_velocity(transition.command):
                return

        if not self._publish_goal_reached(transition.goal_reached, robot_pose):
            # The completion validation fault has already commanded an exact
            # stop and latched a mandatory explicit-restart fault.
            return

        if transition.request_replan:
            self._publish_terminal_replan_request()
        if transition.request_general_replan:
            self._publish_general_replan_request(transition.reason)

        # Stop controller #
        if transition.request_disable and self._enabled:
            self._enabled = False
            self._publish_enabled()

        self._set_state(transition.state)
        self._publish_operator_mode_status()

        # Something to log ? #
        if transition.reason:
            warning_key = transition.state.lower()
            self._warn_throttled(warning_key, transition.reason)

    ###########
    # Helpers #
    ###########

    ##################
    # Core callbacks #
    ##################
    def _start_callback(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:

        del request

        # Already on #
        if self._enabled:
            response.success = True
            response.message = "Navigation controller is already enabled"
            return response

        # No target #
        if not self.pursuit.has_target:
            response.success = False
            response.message = (
                "No valid path or goal-only target is available; "
                f"wait for {self.ros_config.global_plan_topic}"
            )
            return response

        now_ns = self.get_clock().now().nanoseconds
        path_expired = False
        if self._path_sample_ns is not None:
            path_age = (now_ns - self._path_sample_ns) * 1.0e-9
            if path_age < 0.0:
                response.success = False
                response.message = (
                    "The latest path source stamp is in the future; "
                    "wait for a fresh global plan"
                )
                return response

            path_expired = (
                self.ros_config.path_timeout > 0.0
                and path_age > self.ros_config.path_timeout
            )

        # Verify the same frame and freshness used by the running control loop.
        # A rejected request leaves the previous fault and enable state intact.
        robot_pose = self._lookup_robot_pose(now_ns, fault_on_failure=False)
        if robot_pose is None:
            response.success = False
            response.message = (
                f"No usable TF from {self.ros_config.base_frame} to "
                f"{self._path_frame}. Wait for a valid, fresh robot pose."
            )
            return response

        if path_expired:
            timeout_exempt = (
                self.ros_config.ignore_path_timeout_in_terminal_approach
                and self.pursuit.has_path
                and self._terminal_approach_path_timeout_exempt(robot_pose[0], robot_pose[1])
            )
            if not timeout_exempt:
                response.success = False
                response.message = "The latest path is stale; wait for a fresh global plan"
                return response

            self._warn_throttled(
                "start_terminal_approach_path_timeout_exempt",
                "START accepted an older path because the robot is already "
                "inside the bounded terminal approach",
            )

        # Can we ping odom #
        _, _, _, odometry_valid = self._current_velocity(now_ns)
        if self.ros_config.require_odometry and not odometry_valid:
            response.success = False
            response.message = (
                "Odometry is missing or stale; controller was not started"
            )
            return response

        self._command_invalid_latched = False
        self._latched_fault = None

        # Keep the installed path/goal, but reset transient execution state so a   #
        # stopped or faulted controller restarts cleanly from zero command memory. #
        self.pursuit.reset_for_start()
        self._alignment_authorized = False
        self._reset_terminal_rotation_authorization()
        self._publish_operator_mode_status()

        # Start control-loop gap monitoring from this successful re-enable point #
        self._last_control_ns = self._steady_now_ns()

        self._enabled = True
        self._publish_enabled()
        self._publish_goal_reached(False)
        self._set_state("STARTED")

        response.success = True
        response.message = "Navigation controller enabled"
        self.get_logger().info("Start service accepted; controller motion is enabled.")

        return response

    def _stop_callback(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:

        del request

        self._enabled = False
        self._publish_enabled()

        # Stop controller #
        self._reset_terminal_rotation_authorization()
        self._alignment_authorized = False
        transition = self.pursuit.stop()
        if transition.command is not None:
            self._publish_velocity(transition.command)

        self._publish_goal_reached(transition.goal_reached)
        self._publish_operator_mode_status()
        self._set_state(transition.state)

        response.success = True
        response.message = ("Navigation controller disabled and zero velocity published")
        self.get_logger().info("Stop service accepted; controller motion is disabled.")

        return response

    def _terminal_approach_path_timeout_exempt(
        self,
        robot_x: float,
        robot_y: float,
    ) -> bool:
        """
        The path has exceeded path_timeout. Are we close enough to the goal that we should temporarily
        keep using this already-accepted path instead of dropping it?”
        """
        if not self.ros_config.ignore_path_timeout_in_terminal_approach:
            return False

        path = self.pursuit.path
        if path is None:
            return False

        goal = path.points[-1]
        distance_to_goal = math.hypot(robot_x - goal.x, robot_y - goal.y)

        return (
            math.isfinite(distance_to_goal)
            and distance_to_goal <= self.ros_config.terminal_approach_distance
        )

    def _validated_path_source_stamp_ns(
        self,
        message: Path,
    ) -> Optional[int]:
        """
        Check whether the incoming path timestamp is trustworthy enough to accept the path,
        then return that timestamp.
        """
        now_ns = self.get_clock().now().nanoseconds
        source_stamp_ns = Time.from_msg(message.header.stamp).nanoseconds

        if source_stamp_ns <= 0:
            if not self.ros_config.is_sim:
                self._reject_path(
                    "Rejecting zero-stamped path on real hardware; "
                    "Path.header.stamp must identify the plan generation time"
                )
                return None

            self._warn_throttled(
                "zero_stamp_path_sim",
                "Simulation path has a zero source stamp; using callback receive "
                "time for compatibility",
            )
            return now_ns

        age = (now_ns - source_stamp_ns) * 1.0e-9
        if age < 0.0:
            self._reject_path(
                "Rejecting path whose source stamp is %.3f s in the future"
                % (-age)
            )

            return None

        if (self.ros_config.path_timeout > 0.0 and age > self.ros_config.path_timeout):
            self._reject_path(
                "Rejecting stale path: source age %.3f s exceeds "
                "path_timeout %.3f s"
                % (age, self.ros_config.path_timeout)
            )

            return None

        return source_stamp_ns

    def _odom_callback(self, message: Odometry) -> None:
        speed = float(message.twist.twist.linear.x)
        lateral_speed = float(message.twist.twist.linear.y)
        angular_speed = float(message.twist.twist.angular.z)

        if not all(
            math.isfinite(value)
            for value in (speed, lateral_speed, angular_speed)
        ):
            self._warn_throttled(
                "bad_odom",
                "Ignoring non-finite odometry velocity (linear.x/y or angular.z)",
            )
            return

        receive_time_ns = self.get_clock().now().nanoseconds
        message_stamp_ns = Time.from_msg(message.header.stamp).nanoseconds

        if message_stamp_ns <= 0 and not self.ros_config.is_sim:
            self._warn_throttled(
                "zero_stamp_odom",
                "Ignoring zero-stamped odometry on real hardware",
            )
            return

        if (
            self._odom_sample_ns is not None
            and message_stamp_ns > 0
            and message_stamp_ns < self._odom_sample_ns
        ):
            self._warn_throttled(
                "out_of_order_odom",
                "Ignoring out-of-order odometry sample: stamp %.6f s is older "
                "than the latest accepted %.6f s"
                % (
                    message_stamp_ns * 1.0e-9,
                    self._odom_sample_ns * 1.0e-9,
                ),
            )
            return

        self._odom_speed = speed
        self._odom_lateral_speed = lateral_speed
        self._odom_angular_speed = angular_speed
        self._odom_sample_ns = (message_stamp_ns if message_stamp_ns > 0 else receive_time_ns)

    def _global_plan_callback(self, message: GlobalPlan) -> None:
        """
            Parse path
        """
        session_id = int(message.session_id)
        plan_id = int(message.plan_id)

        if session_id <= 0 or plan_id <= 0:
            self._active_session_id = None
            self._active_plan_id = None
            self._reject_path(
                "GlobalPlan.session_id and plan_id must both be greater than zero; "
                "refusing an uncorrelatable execution plan"
            )

            return

        if (
            self._active_session_id == session_id
            and self._active_plan_id is not None
            and plan_id <= self._active_plan_id
        ):
            self._warn_throttled(
                "stale_global_plan",
                "Ignoring stale/duplicate GlobalPlan %d from session %d; "
                "latest accepted plan_id is %d"
                % (plan_id, session_id, self._active_plan_id),
            )
            return

        # A new generation alone can release a blocked alignment; never
        # auto-resume a rejected rotation on the same plan.
        self._alignment_authorized = False
        self._alignment_blocked = False
        self._alignment_block_reason = ""
        self._reset_terminal_rotation_authorization()

        # A new manager generation defines a new tracking-error episode.
        self._reset_tracking_error_metrics()
        self._publish_tracking_error_limit()

        # Copy path #
        self._active_session_id = session_id
        self._active_plan_id = plan_id
        self._path_callback(message.path, session_id)

    def _accept_goal_only_path(
        self,
        message: Path,
        frame: str,
        path_sample_ns: int,
        session_id: int,
    ) -> None:

        pose_stamped = message.poses[0]
        pose_frame = pose_stamped.header.frame_id.strip()
        if pose_frame and pose_frame != frame:
            self._reject_path(
                "Goal-only path pose frame '%s' differs from path frame '%s'"
                % (pose_frame, frame)
            )
            return

        position = pose_stamped.pose.position
        if not all(
            math.isfinite(value)
            for value in (position.x, position.y, position.z)
        ):
            self._reject_path("Goal-only target has a non-finite position")
            return

        orientation = pose_stamped.pose.orientation
        if quaternion_is_unset(
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w,
        ):
            self._reject_path(
                "Goal-only target has no orientation; an explicit goal yaw is required"
            )
            return

        yaw = path_quaternion_to_yaw(
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w,
        )
        if yaw is None:
            self._reject_path("Goal-only target has a malformed quaternion")
            return

        target = PathPoint(position.x, position.y, yaw)
        self._path_frame = frame
        self._path_sample_ns = path_sample_ns

        # Add goal-only path to the controller #
        try:
            transition = self.pursuit.install_goal_only(
                target,
                frame,
                self._enabled,
                session_id,
            )
        except ValueError as exception:
            self._reject_path(f"Invalid goal-only target: {exception}")
            return

        # Might send zero vel - the goal only path might be ok #
        self._apply_core_transition(transition)
        self.get_logger().info(
            "Accepted guarded goal-only target in frame='%s'; "
            "translation is prohibited" % frame
        )


    def _path_callback(self, message: Path, session_id: int) -> None:
        if not message.poses:
            self._hold_for_plan(
                "Global plan manager invalidated the active generation; "
                "holding zero until a validated replacement arrives"
            )
            return

        # Path time is good #
        path_sample_ns = self._validated_path_source_stamp_ns(message)
        if path_sample_ns is None:
            return

        # Validate frame #
        frame = message.header.frame_id.strip()
        if not frame:
            if not self.ros_config.is_sim:
                self._reject_path(
                    "Rejecting path with empty Path.header.frame_id on real hardware; "
                    "the plan manager must publish the authoritative TF frame"
                )
                return
            frame = self.ros_config.fallback_path_frame
            self._warn_throttled(
                "empty_path_frame_sim",
                "Simulation path has an empty Path.header.frame_id; using "
                "fallback_path_frame='%s' for compatibility" % frame,
            )

        if frame.startswith("/"):
            self._reject_path(
                "Path frame '%s' starts with '/'; publish a valid TF frame ID"
                % frame
            )
            return

        # Goal only #
        if len(message.poses) == 1:
            self._accept_goal_only_path(
                message,
                frame,
                path_sample_ns,
                session_id,
            )
            return

        points: list[PathPoint] = []
        for pose_index, pose_stamped in enumerate(message.poses):
            pose_frame = pose_stamped.header.frame_id.strip()
            if pose_frame and pose_frame != frame:
                self._reject_path(
                    "Path contains mixed frames ('%s' and '%s'); transform it "
                    "to one frame before tracking" % (frame, pose_frame)
                )
                return

            position = pose_stamped.pose.position
            if not all(
                math.isfinite(value)
                for value in (position.x, position.y, position.z)
            ):
                self._reject_path(
                    "Path pose %d has a non-finite position" % pose_index
                )
                return

            orientation = pose_stamped.pose.orientation
            if quaternion_is_unset(
                orientation.x,
                orientation.y,
                orientation.z,
                orientation.w,
            ):
                if not self.pursuit.config.forward_only:
                    self._reject_path(
                        "Path pose %d has no orientation; missing path yaws are "
                        "accepted only when forward_only is true" % pose_index
                    )
                    return
                yaw = None
            else:
                yaw = path_quaternion_to_yaw(
                    orientation.x,
                    orientation.y,
                    orientation.z,
                    orientation.w,
                )
                if yaw is None:
                    self._reject_path(
                        "Path pose %d has a malformed non-zero quaternion"
                        % pose_index
                    )
                    return

            # Append point -> point is good #
            points.append(PathPoint(position.x, position.y, yaw))

        # Store points to PathGeometry.
        #
        # For direction-aware paths, obtain the current physical robot yaw as a
        # non-faulting initialization hint.  PathGeometry uses it only when the
        # FIRST segment is nearly perpendicular to the supplied waypoint yaw and
        # the normal cosine forward/reverse classifier is therefore ambiguous.
        initial_robot_yaw: Optional[float] = None
        if not self.pursuit.config.forward_only:
            initial_pose = self._lookup_robot_pose(
                self.get_clock().now().nanoseconds,
                path_frame=frame,
                fault_on_failure=False,
            )
            if initial_pose is not None:
                initial_robot_yaw = initial_pose[2]

        try:
            path = PathGeometry(
                points,
                min_point_spacing=self.pursuit.config.min_path_point_spacing,
                min_yaw_spacing=self.pursuit.config.min_path_yaw_spacing,
                reverse_detection_cosine=self.pursuit.config.reverse_detection_cosine,
                forward_only=self.pursuit.config.forward_only,
                initial_robot_yaw=initial_robot_yaw,
                allow_reverse=self.pursuit.config.allow_reverse,
            )
        except ValueError as exception:
            self._reject_path(f"Invalid path: {exception}")
            return

        if path.initial_direction_resolution is not None:
            (
                resolved_direction,
                forward_error,
                reverse_error,
            ) = path.initial_direction_resolution

            self.get_logger().info(
                "Resolved ambiguous initial path direction from current robot yaw: "
                "forward_error=%.1f deg, reverse_error=%.1f deg -> %s"
                % (
                    math.degrees(forward_error),
                    math.degrees(reverse_error),
                    "REVERSE" if resolved_direction < 0 else "FORWARD",
                )
            )

        if path.has_reverse and not self.pursuit.config.allow_reverse:
            self._reject_path(
                "Path contains reverse motion, but allow_reverse is false. "
                "Use a forward-only TSPA* profile or explicitly enable reverse."
            )
            return

        self._path_frame = frame
        self._path_sample_ns = path_sample_ns

        # Add path to the controller #
        try:
            transition = self.pursuit.install_path(
                path,
                frame,
                self._enabled,
                session_id,
            )
        except ValueError as exception:
            self._reject_path(f"Invalid path: {exception}")
            return

        # Apply transition to ROS #
        self._apply_core_transition(transition)

        self.get_logger().info(
            "Accepted path: %d poses after filtering, %.2f m, frame='%s', "
            "direction cusps=%d"
            % (
                len(path.points),
                path.length,
                frame,
                len(path.cusps),
            )
        )

    ######################
    # Main node callback #
    ######################
    def _control_cycle(self) -> None:

        now = self.get_clock().now()
        now_ns = now.nanoseconds
        steady_now_ns = self._steady_now_ns()
        dt, raw_control_gap = self._control_dt(steady_now_ns)

        # Fault only when a real control-loop gap is available, it exceeds the           #
        # allowed limit, no fault is already latched, and motion is still relevant       #
        # because the controller is enabled or the last commanded velocity was non-zero. #
        if (
            raw_control_gap is not None
            and raw_control_gap > self.ros_config.max_control_gap
            and self._latched_fault is None
            and not self._command_invalid_latched
            and (
                self._enabled
                or self.pursuit.last_linear_command != 0.0
                or self.pursuit.last_angular_command != 0.0
            )
        ):
            self._force_restart_fault_stop(
                "CONTROL_LOOP_OVERRUN",
                "Control loop gap %.3f s exceeded max_control_gap %.3f s; "
                "motion is disabled until an explicit successful START"
                % (raw_control_gap, self.ros_config.max_control_gap),
            )
            return

        # Keep a numerically invalid controller latched in a fail-closed state until #
        # an explicit successful START clears the fault.                             #
        if self._command_invalid_latched:
            self._publish_exact_zero()
            self._set_state("COMMAND_INVALID")
            return

        # Keep any restart-required fault latched, continuously commanding zero and #
        # preserving the original fault state until START successfully clears it.   #
        if self._latched_fault is not None:
            fault_state, _ = self._latched_fault
            self._publish_exact_zero()
            self._set_state(fault_state)
            return

        # When execution is disabled, do not run the controller. Report whether the   #
        # target was completed, no target is installed, or a retained target is ready #
        # to resume on the next successful START.                                     #
        if not self._enabled:
            if self.pursuit.completed_latched:
                self._set_state("GOAL_REACHED")
            elif not self.pursuit.has_target:
                self._set_state("DISABLED")
            else:
                self._set_state("READY")
            return

        # If enabled without a valid target, hold zero and wait for a new plan while    #
        # preserving BLOCKED_WAITING_FOR_PLAN if the manager explicitly invalidated it. #
        if not self.pursuit.has_target:
            if self.ros_config.publish_zero_when_waiting_for_path:
                self._publish_exact_zero()
            if self._last_state != "BLOCKED_WAITING_FOR_PLAN":
                self._set_state("WAITING_FOR_PATH")
            return

        # Enforce runtime path freshness. If the active path is too old, normally stop #
        # and wait for a replacement. Near the final goal, optionally keep the already #
        # accepted path long enough to finish the bounded terminal approach.           #
        robot_pose_for_timeout: Optional[tuple[float, float, float]] = None
        if self._path_sample_ns is not None: # ts is available
            path_age = (now_ns - self._path_sample_ns) * 1.0e-9
            if path_age < 0.0:
                self._hold_for_plan(
                    "The active path source stamp is in the future; "
                    "holding zero until a fresh plan arrives"
                )
                return

            if (self.ros_config.path_timeout > 0.0 and path_age > self.ros_config.path_timeout):
                timeout_exempt = False

                if (self.ros_config.ignore_path_timeout_in_terminal_approach and self.pursuit.has_path):
                    robot_pose_for_timeout = self._lookup_robot_pose(now_ns)
                    if robot_pose_for_timeout is None:
                        return

                    # Test if near the goal #
                    timeout_exempt = self._terminal_approach_path_timeout_exempt(
                        robot_pose_for_timeout[0],
                        robot_pose_for_timeout[1],
                    )

                if not timeout_exempt:
                    self._hold_for_plan(
                        "No fresh global navigation target was received before "
                        "path_timeout (freshness uses Path.header.stamp)"
                    )
                    return
                else:
                    self._warn_throttled(
                        "terminal_approach_path_timeout_exempt",
                        "Active path exceeded path_timeout inside the bounded "
                        "terminal approach; retaining the already accepted path "
                        "while periodic replanning is intentionally suppressed",
                    )

        # No timeout or timeout_exempt and reached is False -> Follow the path #

        # Odom #
        speed, lateral_speed, angular_speed, odometry_valid = (self._current_velocity(now_ns))
        if self.ros_config.require_odometry and not odometry_valid:
            self._fault_stop(
                "ODOM_TIMEOUT",
                "Odometry is missing or stale",
            )
            return

        # Robot pose #
        robot_pose = robot_pose_for_timeout or self._lookup_robot_pose(now_ns)
        if robot_pose is None:
            return
        robot_x, robot_y, robot_yaw = robot_pose

        # Form the controller input #
        step_input = CoreStepInput(
            robot_x=robot_x,
            robot_y=robot_y,
            robot_yaw=robot_yaw,
            measured_forward_speed=speed,
            measured_lateral_speed=lateral_speed,
            measured_angular_speed=angular_speed,
            odometry_valid=odometry_valid,
            odom_sample_ns=self._odom_sample_ns if odometry_valid else None,
            dt=dt,
            now_steady_s=steady_now_ns * 1.0e-9,
            alignment_execution_allowed=self._alignment_authorized,
            terminal_rotation_execution_allowed=self._terminal_rotation_authorized,
            terminal_rotation_kind=self._terminal_rotation_authorized_kind or "",
        )

        if self._alignment_blocked:
            # Stay stopped while manager generates a *new plan*. Repeat event
            # at a bounded rate only after fresh odometry confirms a stop.
            self.pursuit.force_zero()
            self._publish_exact_zero()
            self._set_state("ALIGNMENT_BLOCKED_WAITING_FOR_REPLAN")
            if self.pursuit.alignment_stop_confirmed(step_input):
                self._publish_general_replan_request()
            return

        # Call controller #
        try:
            transition = self.pursuit.step(step_input)
        except (ArithmeticError, ValueError) as exception:
            self._latch_command_invalid(
                f"Controller core validation failed: {exception}"
            )
            return

        # Publish diagnostics immediately after the trusted controller step,
        # even when a subsequent rotation-safety gate refuses the motion.
        # No extra projection or TF lookup is performed here.
        tracking_error = self.pursuit.accepted_tracking_error
        self._publish_tracking_error_metrics(tracking_error)
        self._publish_tracking_yaw_metrics(self.pursuit.accepted_yaw_error)
        self._maybe_log_tracking_error(
            tracking_error, steady_now_ns, transition.state,
        )

        # Goal yaw and terminal XY-recovery heading turns share the same
        # collision gate, independently from automatic path alignment. The core
        # emits no terminal angular command until a measured stop is confirmed
        # and the live footprint sweep is clear. Authorization belongs only to
        # ONE contiguous rotation episode: leaving the rotate state resets it.
        terminal_wait_states = {
            "WAITING_FOR_GOAL_ROTATION_SAFETY": "goal",
            "WAITING_FOR_TERMINAL_RECOVERY_ROTATION_SAFETY": "recovery",
        }
        terminal_rotate_states = {
            "ALIGNING_GOAL_YAW": "goal",
            "TERMINAL_RECOVERY_ALIGN": "recovery",
        }
        if transition.state in terminal_wait_states:
            self._alignment_authorized = False
            rotation_kind = terminal_wait_states[transition.state]
            if transition.alignment_target_yaw is None:
                self._block_alignment("Missing terminal rotation target heading")
                return
            if self._terminal_rotation_stop_confirmed(step_input, rotation_kind):
                safe, reason = self._terminal_rotation_sweep_safe(
                    robot_pose, transition.alignment_target_yaw, now_ns,
                    angular_speed, transition.command.angular if transition.command else 0.0,
                )
                if safe:
                    # The next control cycle may rotate; the active rotation
                    # is checked again before *every* angular command.
                    self._terminal_rotation_authorized = True
                    self._terminal_rotation_authorized_kind = rotation_kind
                    self._terminal_rotation_recent_target_yaw = transition.alignment_target_yaw
                else:
                    self._block_alignment(
                        f"{rotation_kind} rotation unsafe: {reason}"
                    )
                    return
        elif transition.state in terminal_rotate_states:
            self._alignment_authorized = False
            rotation_kind = terminal_rotate_states[transition.state]
            if not (self._terminal_rotation_authorized
                    and self._terminal_rotation_authorized_kind == rotation_kind):
                self._block_alignment(
                    f"Unauthorized {rotation_kind} rotation command"
                )
                return
            if transition.alignment_target_yaw is None:
                self._block_alignment("Missing active terminal rotation heading")
                return
            safe, reason = self._terminal_rotation_sweep_safe(
                robot_pose, transition.alignment_target_yaw, now_ns,
                angular_speed, transition.command.angular if transition.command else 0.0,
            )
            if not safe:
                self._block_alignment(
                    f"{rotation_kind} rotation became unsafe: {reason}"
                )
                return
            self._terminal_rotation_recent_target_yaw = transition.alignment_target_yaw
        elif transition.state in {
            "STOPPING_AFTER_ALIGNMENT",
            "TERMINAL_RECOVERY_STOPPING_AFTER_ALIGNMENT",
            "TERMINAL_RECOVERY_ALIGNMENT_STOP_CONFIRMING",
        } and self._terminal_rotation_recent_target_yaw is not None:
            # The angular slew limiter/robot inertia may continue turning after
            # the core leaves ALIGNING_GOAL_YAW or TERMINAL_RECOVERY_ALIGN.
            # Check the residual turn until measured and commanded rotation stop;
            # do NOT retain permission for a *new* alignment episode.
            safe, reason = self._terminal_rotation_sweep_safe(
                robot_pose, self._terminal_rotation_recent_target_yaw, now_ns,
                angular_speed, transition.command.angular if transition.command else 0.0,
            )
            if not safe:
                self._block_alignment(f"Terminal rotation braking unsafe: {reason}")
                return
            self._reset_terminal_rotation_authorization(preserve_braking_target=True)
        else:
            self._reset_terminal_rotation_authorization()

        # Automatic alignment is optional and planner-agnostic, not a license
        # to rotate wherever Pure Pursuit sees a large bearing. Hold until *physically*
        # stopped; sweep the shared rectangular footprint over all intermediate
        # orientations before allowing angular velocity.
        if transition.state == "HEADING_ERROR_REPLAN_REQUIRED":
            self._block_alignment(transition.reason or "Excessive path heading deviation")
            # The latched block requests replanning only after a confirmed stop.
            return
        elif transition.state == "WAITING_FOR_ALIGNMENT_SAFETY":
            if self.pursuit.alignment_stop_confirmed(step_input):
                if transition.alignment_target_yaw is None:
                    self._block_alignment("Missing alignment heading")
                    return
                safe, reason = self._rotation_sweep_safe(
                    robot_pose, transition.alignment_target_yaw, now_ns,
                )
                if safe:
                    self._alignment_authorized = True  # Next control cycle
                else:
                    self._block_alignment(reason)
                    self._publish_general_replan_request()
                    return
        elif transition.state == "ALIGNING_TO_PATH":
            if transition.alignment_target_yaw is None:
                self._block_alignment("Missing active alignment heading")
                return
            safe, reason = self._rotation_sweep_safe(
                robot_pose, transition.alignment_target_yaw, now_ns,
            )
            if not safe:
                self._block_alignment(reason)
                return
        else:
            self._alignment_authorized = False

        # Publish completion using exactly the validated pose supplied to the
        # successful controller step; do not acquire a later TF measurement.
        self._apply_core_transition(transition, robot_pose=robot_pose)

def main(
    args: Optional[list[str]] = None,
    *,
    node_class: type[AdaptivePurePursuitNode] = AdaptivePurePursuitNode,
) -> None:
    try:
        run_ros_node(node_class, args, before_shutdown=node_class.publish_final_stop)
    except Exception as error:
        rclpy.logging.get_logger("navigation_controller").fatal(str(error))
        raise


if __name__ == "__main__":
    main()
