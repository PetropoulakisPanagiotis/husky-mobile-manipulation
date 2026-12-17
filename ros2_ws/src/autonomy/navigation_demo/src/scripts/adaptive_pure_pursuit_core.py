#!/usr/bin/env python3
"""ROS-independent stateful Adaptive Pure Pursuit controller core."""

from __future__ import annotations

from typing import Optional
from dataclasses import dataclass

import math

from adaptive_pure_pursuit_geometry import (
    DirectionCusp,
    PathGeometry,
    PathPoint,
    clamp,
    enforce_lateral_acceleration_limit,
    goal_completion_step,
    goal_yaw_angular_target,
    limit_angular_velocity,
    limit_linear_velocity,
    motion_is_stopped,
    normalize_angle,
    projection_progress_window,
    pure_pursuit_curvature,
)


@dataclass(frozen=True)
class PursuitConfig:
    """
    Controller-only parameters.
    """

    # General #
    auto_disable_at_goal: bool = True

    # Velocity limits #
    desired_linear_velocity: float = 0.25
    max_forward_velocity: float = 0.35
    max_reverse_velocity: float = 0.18
    max_angular_velocity: float = 0.35

    # Acceleration limits #
    max_linear_acceleration: float = 0.20
    max_linear_deceleration: float = 0.35
    # Conservative deceleration assumed by the stopping-speed profile.
    # Keep <= max_linear_deceleration so APP starts slowing early while the
    # command limiter still retains the stronger physical braking authority.
    stopping_deceleration: float = 0.25
    max_angular_acceleration: float = 0.50
    max_lateral_acceleration: float = 0.20

    # Direction / reverse #
    forward_only: bool = True
    allow_reverse: bool = False
    reverse_detection_cosine: float = 0.20

    # Path tracking #
    lookahead_distance: float = 0.55
    min_lookahead_distance: float = 0.40
    max_lookahead_distance: float = 0.90
    lookahead_time: float = 0.80         # m * m/s = m -> speed * dt
    max_path_deviation: float = 0.75

    # Tracking-error speed regulation #
    # Keep normal speed while the robot is close to the path. If the accepted
    # path projection exceeds the threshold, cap tracking speed to a fraction
    # of the normal directional cruise speed. max_path_deviation remains the
    # existing hard stop/fault condition.
    tracking_error_slowdown_enabled: bool = True
    tracking_error_slowdown_enter_threshold: float = 0.05
    tracking_error_slowdown_exit_threshold: float = 0.04
    tracking_error_slowdown_speed_scale: float = 0.50

    # Final-goal approach speed cap #
    # Use the conservative minimum of trusted remaining path arc length and
    # direct goal XY distance. The planner begins decelerating before this
    # boundary, and the cap is enforced on the final command as a fail-safe.
    goal_approach_speed_limit_distance: float = 0.35
    goal_approach_max_velocity: float = 0.12

    # Path heading alignment #
    rotate_to_path_heading: bool = True # Legacy master switch
    # Independent, planner-agnostic switch for *automatic* in-place alignment.
    # When false, a large deviation from the path pose yaw holds and replans.
    enable_auto_heading_alignment: bool = True
    max_path_heading_error: float = math.radians(75.0)
    rotate_to_path_heading_enter_threshold: float = math.radians(60.0)
    rotate_to_path_heading_exit_threshold: float = math.radians(43.0)
    path_heading_kp: float = 1.5

    # Path geometry #
    min_path_point_spacing: float = 0.01 # meters
    min_path_yaw_spacing: float = math.radians(2.0)

    # Path projection #
    projection_localization_margin: float = 0.25
    projection_backward_margin: float = 0.25
    initial_projection_max_s: float = 1.00

    # Direction-change cusp #
    cusp_position_tolerance: float = 0.10
    cusp_speed_tolerance: float = 0.04             # Actually stopped?
    cusp_angular_speed_tolerance: float = 0.05
    direction_change_stop_dwell_time: float = 0.15 # Stay stopped for that seconds
    direction_change_min_odom_samples: int = 3     # How many fresh odom samples

    # Goal completion #
    # Independent along-path gate for entering terminal goal completion.
    # Keep this separate from Pure Pursuit lookahead tuning.
    goal_path_progress_tolerance: float = 0.40
    # Strict final XY success tolerance. The wider re-entry threshold below is
    # used only while final yaw alignment is still physically in progress.
    goal_position_tolerance: float = 0.10
    goal_position_realign_tolerance: float = 0.13

    # Small, bounded terminal XY recovery performed only after a verified stop.
    # Errors larger than this are handed back to GlobalPlanManager/global planner.
    terminal_position_recovery_max_distance: float = 0.20
    # Recover comfortably inside the strict success circle so a subsequent
    # rotate-in-place maneuver has positional-noise/drift headroom.
    terminal_position_recovery_target_tolerance: float = 0.07
    terminal_position_recovery_velocity: float = 0.10
    # Proportional steering ONLY during terminal XY recovery translation.
    # In-place recovery/path alignment still uses path_heading_kp.
    terminal_recovery_heading_kp: float = 1.50
    terminal_position_recovery_heading_tolerance: float = math.radians(12.0)
    terminal_position_recovery_stop_dwell_time: float = 0.15
    terminal_position_recovery_min_odom_samples: int = 3
    # Bound repeated final-yaw <-> XY-recovery cycles. A new authoritative plan
    # starts a fresh terminal episode and therefore resets this counter.
    terminal_position_recovery_max_attempts: int = 2
    # Hard bound for one local-recovery attempt, starting before the initial
    # STOPPING_AT_GOAL confirmation and including heading alignment/translation.
    terminal_position_recovery_timeout: float = 10.0
    # While translating, require this much net XY improvement within each
    # progress timeout. Rotate-in-place and commanded stopping pause this timer.
    terminal_position_recovery_progress_timeout: float = 1.5
    terminal_position_recovery_min_progress: float = 0.01

    goal_yaw_tolerance: float = math.radians(5.0)
    goal_yaw_realign_tolerance: float = math.radians(7.0)
    goal_stop_speed_tolerance: float = 0.04
    goal_stop_angular_speed_tolerance: float = 0.05
    goal_dwell_time: float = 0.50

    # Goal yaw alignment #
    rotate_to_goal: bool = True
    goal_yaw_kp: float = 1.5

    def validate(self) -> None:
        # Boolean parameters #
        boolean_parameters = {
            "auto_disable_at_goal": self.auto_disable_at_goal,
            "forward_only": self.forward_only,
            "allow_reverse": self.allow_reverse,
            "tracking_error_slowdown_enabled": (
                self.tracking_error_slowdown_enabled
            ),
            "rotate_to_path_heading": self.rotate_to_path_heading,
            "enable_auto_heading_alignment": self.enable_auto_heading_alignment,
            "rotate_to_goal": self.rotate_to_goal,
        }
        for name, value in boolean_parameters.items():
            if not isinstance(value, bool):
                raise ValueError(f"{name} must be a bool")

        # Strictly positive numeric parameters #
        strictly_positive = {
            "desired_linear_velocity": self.desired_linear_velocity,
            "max_forward_velocity": self.max_forward_velocity,
            "max_reverse_velocity": self.max_reverse_velocity,
            "max_angular_velocity": self.max_angular_velocity,
            "max_linear_acceleration": self.max_linear_acceleration,
            "max_linear_deceleration": self.max_linear_deceleration,
            "stopping_deceleration": self.stopping_deceleration,
            "max_angular_acceleration": self.max_angular_acceleration,
            "max_lateral_acceleration": self.max_lateral_acceleration,
            "lookahead_distance": self.lookahead_distance,
            "min_lookahead_distance": self.min_lookahead_distance,
            "max_lookahead_distance": self.max_lookahead_distance,
            "max_path_deviation": self.max_path_deviation,
            "tracking_error_slowdown_enter_threshold": (
                self.tracking_error_slowdown_enter_threshold
            ),
            "goal_approach_speed_limit_distance": (
                self.goal_approach_speed_limit_distance
            ),
            "goal_approach_max_velocity": (
                self.goal_approach_max_velocity
            ),
            "rotate_to_path_heading_enter_threshold": (
                self.rotate_to_path_heading_enter_threshold
            ),
            "rotate_to_path_heading_exit_threshold": (
                self.rotate_to_path_heading_exit_threshold
            ),
            "path_heading_kp": self.path_heading_kp,
            "max_path_heading_error": self.max_path_heading_error,
            "min_path_yaw_spacing": self.min_path_yaw_spacing,
            "cusp_position_tolerance": self.cusp_position_tolerance,
            "cusp_speed_tolerance": self.cusp_speed_tolerance,
            "cusp_angular_speed_tolerance": self.cusp_angular_speed_tolerance,
            "direction_change_stop_dwell_time": (
                self.direction_change_stop_dwell_time
            ),
            "initial_projection_max_s": self.initial_projection_max_s,
            "goal_path_progress_tolerance": (
                self.goal_path_progress_tolerance
            ),
            "goal_position_tolerance": self.goal_position_tolerance,
            "goal_position_realign_tolerance": (
                self.goal_position_realign_tolerance
            ),
            "terminal_position_recovery_max_distance": (
                self.terminal_position_recovery_max_distance
            ),
            "terminal_position_recovery_target_tolerance": (
                self.terminal_position_recovery_target_tolerance
            ),
            "terminal_position_recovery_velocity": (
                self.terminal_position_recovery_velocity
            ),
            "terminal_recovery_heading_kp": (
                self.terminal_recovery_heading_kp
            ),
            "terminal_position_recovery_heading_tolerance": (
                self.terminal_position_recovery_heading_tolerance
            ),
            "terminal_position_recovery_stop_dwell_time": (
                self.terminal_position_recovery_stop_dwell_time
            ),
            "terminal_position_recovery_timeout": (
                self.terminal_position_recovery_timeout
            ),
            "terminal_position_recovery_progress_timeout": (
                self.terminal_position_recovery_progress_timeout
            ),
            "terminal_position_recovery_min_progress": (
                self.terminal_position_recovery_min_progress
            ),
            "goal_yaw_tolerance": self.goal_yaw_tolerance,
            "goal_yaw_realign_tolerance": self.goal_yaw_realign_tolerance,
            "goal_stop_speed_tolerance": self.goal_stop_speed_tolerance,
            "goal_stop_angular_speed_tolerance": (
                self.goal_stop_angular_speed_tolerance
            ),
            "goal_yaw_kp": self.goal_yaw_kp,
        }
        for name, value in strictly_positive.items():
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(
                    f"{name} must be finite and greater than zero"
                )

        if (
            not math.isfinite(self.tracking_error_slowdown_speed_scale)
            or not 0.0 < self.tracking_error_slowdown_speed_scale <= 1.0
        ):
            raise ValueError(
                "tracking_error_slowdown_speed_scale must be finite and in "
                "(0, 1]"
            )

        if self.tracking_error_slowdown_enabled:
            if not (
                self.tracking_error_slowdown_exit_threshold
                < self.tracking_error_slowdown_enter_threshold
            ):
                raise ValueError(
                    "tracking-error slowdown thresholds must satisfy exit < enter"
                )

            if (
                self.tracking_error_slowdown_enter_threshold
                >= self.max_path_deviation
            ):
                raise ValueError(
                    "tracking_error_slowdown_enter_threshold must be less than "
                    "max_path_deviation when tracking-error slowdown is enabled"
                )

        # Non-negative numeric parameters #
        nonnegative = {
            "lookahead_time": self.lookahead_time,
            "goal_dwell_time": self.goal_dwell_time,
            "min_path_point_spacing": self.min_path_point_spacing,
            "projection_localization_margin": (
                self.projection_localization_margin
            ),
            "projection_backward_margin": self.projection_backward_margin,
            "tracking_error_slowdown_exit_threshold": (
                self.tracking_error_slowdown_exit_threshold
            ),
        }
        for name, value in nonnegative.items():
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(
                    f"{name} must be finite and non-negative"
                )

        # Velocity relationships #
        if self.desired_linear_velocity > self.max_forward_velocity:
            raise ValueError(
                "desired_linear_velocity must not exceed "
                "max_forward_velocity"
            )

        if (
            self.goal_approach_max_velocity
            > self.max_forward_velocity
        ):
            raise ValueError(
                "goal_approach_max_velocity must not exceed "
                "max_forward_velocity"
            )

        if (
            self.allow_reverse
            and self.goal_approach_max_velocity
            > self.max_reverse_velocity
        ):
            raise ValueError(
                "goal_approach_max_velocity must not exceed "
                "max_reverse_velocity when reverse is enabled"
            )

        if (
            self.goal_approach_speed_limit_distance
            <= self.goal_position_tolerance
        ):
            raise ValueError(
                "goal_approach_speed_limit_distance must be greater than "
                "goal_position_tolerance"
            )

        # Stopping-profile relationship: the speed planner must not assume
        # stronger braking than the command limiter is actually allowed to use.
        if self.stopping_deceleration > self.max_linear_deceleration:
            raise ValueError(
                "stopping_deceleration must not exceed "
                "max_linear_deceleration"
            )

        # Terminal local recovery is intentionally a tiny maneuver, not another
        # path planner. Larger misses are delegated back to GlobalPlanManager.
        if not (
            self.terminal_position_recovery_target_tolerance
            < self.goal_position_tolerance
            < self.goal_position_realign_tolerance
            < self.terminal_position_recovery_max_distance
        ):
            raise ValueError(
                "terminal position thresholds must satisfy "
                "terminal_position_recovery_target_tolerance "
                "< goal_position_tolerance "
                "< goal_position_realign_tolerance "
                "< terminal_position_recovery_max_distance"
            )

        if (
            self.terminal_position_recovery_velocity
            > self.max_forward_velocity
        ):
            raise ValueError(
                "terminal_position_recovery_velocity must not exceed "
                "max_forward_velocity"
            )

        if (
            self.allow_reverse
            and self.terminal_position_recovery_velocity
            > self.max_reverse_velocity
        ):
            raise ValueError(
                "terminal_position_recovery_velocity must not exceed "
                "max_reverse_velocity when reverse is enabled"
            )

        if self.terminal_position_recovery_heading_tolerance > math.pi:
            raise ValueError(
                "terminal_position_recovery_heading_tolerance must be <= pi"
            )

        if (
            self.terminal_position_recovery_progress_timeout
            > self.terminal_position_recovery_timeout
        ):
            raise ValueError(
                "terminal_position_recovery_progress_timeout must not exceed "
                "terminal_position_recovery_timeout"
            )

        terminal_recovery_band = (
            self.terminal_position_recovery_max_distance
            - self.terminal_position_recovery_target_tolerance
        )
        if self.terminal_position_recovery_min_progress > terminal_recovery_band:
            raise ValueError(
                "terminal_position_recovery_min_progress must not exceed the "
                "local-recovery distance band"
            )

        # Lookahead relationships #
        if not (
            self.min_lookahead_distance
            <= self.lookahead_distance
            <= self.max_lookahead_distance
        ):
            raise ValueError(
                "lookahead distances must satisfy min <= nominal <= max"
            )

        # Path-heading alignment hysteresis #
        if not (
            0.0
            < self.rotate_to_path_heading_exit_threshold
            < self.rotate_to_path_heading_enter_threshold
            <= math.pi
        ):
            raise ValueError(
                "rotate-to-path-heading thresholds must satisfy "
                "0 < exit < enter <= pi"
            )

        # A finite positive threshold is required even when automatic alignment
        # is enabled, so disabling it at runtime remains a safe configuration.
        if not (0.0 < self.max_path_heading_error <= math.pi):
            raise ValueError("max_path_heading_error must be in (0, pi]")
        if not (0.0 < self.min_path_yaw_spacing <= math.pi):
            raise ValueError("min_path_yaw_spacing must be in (0, pi]")

        # Goal-yaw hysteresis #
        if not (
            0.0
            < self.goal_yaw_tolerance
            < self.goal_yaw_realign_tolerance
            <= math.pi
        ):
            raise ValueError(
                "goal yaw tolerances must satisfy "
                "0 < goal_yaw_tolerance "
                "< goal_yaw_realign_tolerance <= pi"
            )

        # Direction / reverse configuration #
        if self.forward_only and self.allow_reverse:
            raise ValueError(
                "forward_only and allow_reverse cannot both be true"
            )

        if (
            not math.isfinite(self.reverse_detection_cosine)
            or not 0.0 <= self.reverse_detection_cosine < 1.0
        ):
            raise ValueError(
                "reverse_detection_cosine must be finite and in [0, 1)"
            )

        # Direction-change odometry confirmation #
        if (
            isinstance(self.direction_change_min_odom_samples, bool)
            or not isinstance(self.direction_change_min_odom_samples, int)
            or self.direction_change_min_odom_samples < 1
        ):
            raise ValueError(
                "direction_change_min_odom_samples "
                "must be an integer >= 1"
            )

        if (
            isinstance(self.terminal_position_recovery_min_odom_samples, bool)
            or not isinstance(
                self.terminal_position_recovery_min_odom_samples,
                int,
            )
            or self.terminal_position_recovery_min_odom_samples < 1
        ):
            raise ValueError(
                "terminal_position_recovery_min_odom_samples "
                "must be an integer >= 1"
            )

        if (
            isinstance(self.terminal_position_recovery_max_attempts, bool)
            or not isinstance(
                self.terminal_position_recovery_max_attempts,
                int,
            )
            or self.terminal_position_recovery_max_attempts < 1
        ):
            raise ValueError(
                "terminal_position_recovery_max_attempts "
                "must be an integer >= 1"
            )

        # Stop tolerances must represent an actual near-stop #
        if self.goal_stop_speed_tolerance >= self.max_forward_velocity:
            raise ValueError(
                "goal_stop_speed_tolerance must be less than "
                "max_forward_velocity"
            )

        if self.cusp_speed_tolerance >= self.max_forward_velocity:
            raise ValueError(
                "cusp_speed_tolerance must be less than "
                "max_forward_velocity"
            )

        if self.allow_reverse:
            if self.goal_stop_speed_tolerance >= self.max_reverse_velocity:
                raise ValueError(
                    "goal_stop_speed_tolerance must be less than "
                    "max_reverse_velocity when reverse is enabled"
                )

            if self.cusp_speed_tolerance >= self.max_reverse_velocity:
                raise ValueError(
                    "cusp_speed_tolerance must be less than "
                    "max_reverse_velocity when reverse is enabled"
                )

        if (
            self.goal_stop_angular_speed_tolerance
            >= self.max_angular_velocity
        ):
            raise ValueError(
                "goal_stop_angular_speed_tolerance must be less than "
                "max_angular_velocity"
            )

        if (
            self.cusp_angular_speed_tolerance
            >= self.max_angular_velocity
        ):
            raise ValueError(
                "cusp_angular_speed_tolerance must be less than "
                "max_angular_velocity"
            )

@dataclass(frozen=True)
class VelocityCommand:
    """
    Planar command produced by the pure controller core.
    """

    linear: float
    angular: float


@dataclass(frozen=True)
class CoreStepInput:
    """
    One deterministic controller-cycle input.
    """

    robot_x: float
    robot_y: float
    robot_yaw: float

    measured_forward_speed: float
    measured_lateral_speed: float
    measured_angular_speed: float

    odometry_valid: bool
    odom_sample_ns: Optional[int] # nano seconds 

    dt: float                     # fixed. In ROS side this is estimated per sample
    now_steady_s: float           # seconds
    alignment_execution_allowed: bool = True  # ROS wrapper gates path rotations
    terminal_rotation_execution_allowed: bool = False  # Fail closed until grid sweep is authorized
    terminal_rotation_kind: str = ""  # Bound to the authorized goal/recovery episode


@dataclass(frozen=True)
class CoreTransition:
    """
    Controller result.
    """

    state: str
    goal_reached: bool
    command: Optional[VelocityCommand] = None
    fault_code: Optional[str] = None
    reason: str = ""
    request_disable: bool = False
    # Ask the ROS wrapper to request a fresh obstacle-aware plan from the
    # manager while this transition continues to hold exact zero.
    request_replan: bool = False
    # General generation-bound replan (e.g. tracking stall), distinct from
    # the dedicated terminal-position recovery request channel.
    request_general_replan: bool = False
    alignment_target_yaw: Optional[float] = None


class AdaptivePurePursuitCore:
    """
    Stateful Adaptive Pure Pursuit logic usable with or without ROS 2.
    """

    def __init__(self, config: PursuitConfig) -> None:
        config.validate()

        self.config = config

        # Active target #
        self._path: Optional[PathGeometry] = None
        self._goal_only_target: Optional[PathPoint] = None
        self._path_frame = ""
        self._target_generation = 0  # Path id for replans/target replacements

        # Path progress #
        self._progress_s = 0.0
        # One-cycle path-progress prediction, re-anchored after each accepted projection.
        self._expected_progress_s = 0.0
        self._previous_segment: Optional[int] = None

        # Direction / path alignment #
        self._active_direction = 1
        self._pending_replan_direction: Optional[int] = None # Should I stop before switching to the new path
        self._aligning_to_path = False                       # State variable

        # Direction-change stop confirmation                                      #
        # Example: before switching forward -> reverse at a cusp, verify that the #
        # robot has really stopped. The context ties dwell time and odom samples  #
        # to that exact cusp/replan so old stop evidence cannot be reused         #
        self._direction_change_stop_context: Optional[tuple[object, ...]] = None
        self._direction_change_stop_start_s: Optional[float] = None              # When stop is confirmed
        self._direction_change_stop_sample_count = 0                             # For odom samples
        self._direction_change_stop_last_odom_ns: Optional[int] = None           # Last odom sample ts

        # Previous command #
        self._last_linear_command = 0.0
        self._last_angular_command = 0.0

        # Tracking-error slowdown hysteresis state.
        self._tracking_error_slowdown_active = False
        # Exact progress-gated projection accepted during the current step.
        # ``None`` means path tracking did not accept a projection this cycle.
        self._accepted_tracking_error: Optional[float] = None
        self._accepted_yaw_error: Optional[float] = None

        # Goal completion memory #
        self._completed_latched = False                                        # Goal reached
        self._goal_dwell_start_s: Optional[float] = None                       # Should remain stable for x seconds
        self._goal_phase = "APPROACH"                                          # APPROACH -> .... -> GOAL_REACHED
        # Mission identity plus the authoritative terminal pose. A new plan may
        # preserve terminal/completion state only when it belongs to the same
        # manager session and still describes the same goal pose.
        self._goal_signature: Optional[
            tuple[int, str, float, float, float]
        ] = None  # (mission_id, frame, x, y, yaw)

        # Sticky terminal-position state. Once the final goal has been captured,
        # ordinary Pure Pursuit is not resumed during braking overshoot.
        self._terminal_goal_captured = False
        self._terminal_local_recovery_active = False
        self._terminal_recovery_direction: Optional[int] = None
        # Latch rotate-in-place terminal XY realignment. Without this state,
        # the first non-zero angular command makes ``_goal_motion_is_stopped``
        # false on the next cycle and the controller immediately falls back to
        # STOPPING_TO_REALIGN, producing stop/rotate chatter instead of one
        # continuous alignment maneuver.
        self._terminal_recovery_aligning = False
        self._terminal_recovery_start_s: Optional[float] = None
        self._terminal_recovery_progress_reference_distance: Optional[
            float
        ] = None
        self._terminal_recovery_last_progress_s: Optional[float] = None
        # This counter deliberately survives completion of an individual local
        # recovery. It is reset only with the complete terminal-goal state so
        # repeated yaw/recovery cycles cannot restart their safety budget forever.
        self._terminal_recovery_attempt_count = 0
        self._terminal_replan_required = False
        self._terminal_replan_reason: Optional[str] = None

    @property
    def has_target(self) -> bool:
        return self._path is not None or self._goal_only_target is not None

    @property
    def has_path(self) -> bool:
        return self._path is not None

    @property
    def path(self) -> Optional[PathGeometry]:
        return self._path

    @property
    def goal_only_target(self) -> Optional[PathPoint]:
        return self._goal_only_target

    @property
    def completed_latched(self) -> bool:
        return self._completed_latched

    @property
    def last_linear_command(self) -> float:
        return self._last_linear_command

    @property
    def last_angular_command(self) -> float:
        return self._last_angular_command

    @property
    def active_direction(self) -> int:
        return self._active_direction

    @property
    def progress_s(self) -> float:
        return self._progress_s

    @property
    def expected_progress_s(self) -> float:
        return self._expected_progress_s

    @property
    def aligning_to_path(self) -> bool:
        return self._aligning_to_path

    @property
    def tracking_error_slowdown_active(self) -> bool:
        """Whether tracking-error speed reduction is currently engaged."""
        return self._tracking_error_slowdown_active

    @property
    def accepted_tracking_error(self) -> Optional[float]:
        """Exact progress-gated projection error accepted this control step."""
        return self._accepted_tracking_error

    @property
    def accepted_yaw_error(self) -> Optional[float]:
        """Signed (planned - robot) yaw error at this cycle's accepted XY projection.

        None means there is no accepted path projection or no explicit planner
        orientation. Goal-only/terminal states do not report driving yaw error.
        """
        return self._accepted_yaw_error

    @property
    def terminal_recovery_status(self) -> str:
        """Compact operator-facing status for terminal XY recovery."""
        if self._terminal_replan_required:
            return "REPLAN_REQUIRED"

        if (
            self._direction_change_stop_context is not None
            and self._direction_change_stop_context[0] == "terminal_recovery"
        ):
            return "STOP_CONFIRMING"

        if self._terminal_local_recovery_active:
            if self._terminal_recovery_direction == -1:
                return "ACTIVE_REVERSE"
            if self._terminal_recovery_direction == 1:
                return "ACTIVE_FORWARD"
            return "ACTIVE"

        return "IDLE"

    # We did not reached the goal #
    def _clear_goal_completion(self) -> None:
        self._completed_latched = False
        self._goal_dwell_start_s = None
        self._goal_phase = "APPROACH"

    def _reset_terminal_recovery_attempt(self) -> None:
        self._terminal_local_recovery_active = False
        self._terminal_recovery_direction = None
        self._terminal_recovery_aligning = False
        self._terminal_recovery_start_s = None
        self._terminal_recovery_progress_reference_distance = None
        self._terminal_recovery_last_progress_s = None

        if (
            self._direction_change_stop_context is not None
            and self._direction_change_stop_context[0]
            in {
                "terminal_recovery",
                "terminal_recovery_alignment_complete",
            }
        ):
            self._reset_direction_change_stop_confirmation()

    def _reset_terminal_goal_state(self) -> None:
        self._terminal_goal_captured = False
        self._reset_terminal_recovery_attempt()
        self._terminal_recovery_attempt_count = 0
        self._terminal_replan_required = False
        self._terminal_replan_reason = None

    def _reset_tracking_error_slowdown(self) -> None:
        self._tracking_error_slowdown_active = False

    def _reset_direction_change_stop_confirmation(self) -> None:
        self._direction_change_stop_context = None
        self._direction_change_stop_start_s = None
        self._direction_change_stop_sample_count = 0
        self._direction_change_stop_last_odom_ns = None

    def reset_for_start(self) -> None:
        """
        Clear transient completion/stop evidence before an explicit start.
        """
        self._clear_goal_completion()
        self._reset_terminal_goal_state()
        self._reset_tracking_error_slowdown()
        self._accepted_tracking_error = None
        self._accepted_yaw_error = None
        self._aligning_to_path = False
        self._reset_direction_change_stop_confirmation()

        self.force_zero()

    def stop(self) -> CoreTransition:
        """
        Stop motion without discarding the currently installed target.
        """
        self._aligning_to_path = False
        self._reset_terminal_goal_state()
        self._reset_tracking_error_slowdown()
        self._accepted_tracking_error = None
        self._accepted_yaw_error = None
        self._reset_direction_change_stop_confirmation()
        command = self.force_zero()
        state = "GOAL_REACHED" if self._completed_latched else "DISABLED"
        return CoreTransition(
            state=state,
            goal_reached=self._completed_latched,
            command=command,
        )

    def abort_motion(self) -> VelocityCommand:
        """
        Fail closed while retaining the installed path for an explicit restart.
        """
        self._clear_goal_completion()
        self._reset_terminal_goal_state()
        self._reset_tracking_error_slowdown()
        self._accepted_tracking_error = None
        self._accepted_yaw_error = None
        self._aligning_to_path = False
        self._reset_direction_change_stop_confirmation()
        return self.force_zero()

    def clear_target(self) -> VelocityCommand:
        """
        Discard all active path/goal state and return an exact zero command.
        """
        self._path = None
        self._goal_only_target = None
        self._path_frame = ""
        self._progress_s = 0.0
        self._expected_progress_s = 0.0
        self._previous_segment = None
        self._pending_replan_direction = None
        self._aligning_to_path = False

        self._reset_direction_change_stop_confirmation()
        self._clear_goal_completion()
        self._reset_terminal_goal_state()
        self._reset_tracking_error_slowdown()
        self._accepted_tracking_error = None
        self._accepted_yaw_error = None
        self._goal_signature = None

        return self.force_zero()

    def force_zero(self) -> VelocityCommand:
        """
        Reset internal command memory to an exact zero.
        """
        self._last_linear_command = 0.0
        self._last_angular_command = 0.0

        return VelocityCommand(0.0, 0.0)

    def same_target_as_active(
        self,
        mission_id: int,
        frame: str,
        target_x: float,
        target_y: float,
        target_yaw: float,
    ) -> bool:
        """
        Return whether identity and pose still describe the active mission goal.
        """
        if self._goal_signature is None:
            return False

        old_mission_id, old_frame, old_x, old_y, old_yaw = (
            self._goal_signature
        )
        return (
            mission_id == old_mission_id
            and frame == old_frame
            and math.hypot(target_x - old_x, target_y - old_y)
            <= self.config.goal_position_tolerance
            and abs(normalize_angle(target_yaw - old_yaw))
            <= self.config.goal_yaw_tolerance
        )

    def install_goal_only(
        self,
        target: PathPoint,
        frame: str,
        controller_enabled: bool,
        mission_id: int,
    ) -> CoreTransition:
        """
        Install a one-pose terminal target; translation remains prohibited.
        """
        if (
            isinstance(mission_id, bool)
            or not isinstance(mission_id, int)
            or mission_id <= 0
        ):
            raise ValueError("mission_id must be an integer greater than zero")

        if target.yaw is None or not all(
            math.isfinite(value) for value in (target.x, target.y, target.yaw)
        ):
            raise ValueError("goal-only target must contain finite x/y/yaw")

        same_active_goal = self.same_target_as_active(
            mission_id,
            frame,
            target.x,
            target.y,
            target.yaw,
        )
        replacing_terminal_replan = self._terminal_replan_required

        completion_in_progress = (
            same_active_goal
            and not replacing_terminal_replan
            and (
                self._goal_phase != "APPROACH"
                or self._completed_latched
                or self._terminal_goal_captured
            )
        )

        # New target #
        self._target_generation += 1
        self._path = None
        self._goal_only_target = target
        self._path_frame = frame
        self._progress_s = 0.0
        self._expected_progress_s = 0.0
        self._previous_segment = None
        self._pending_replan_direction = None
        self._aligning_to_path = False
        self._reset_tracking_error_slowdown()
        self._accepted_tracking_error = None
        self._accepted_yaw_error = None
        self._goal_signature = (
            mission_id,
            frame,
            target.x,
            target.y,
            target.yaw,
        )

        # A new mission goal, or a fresh plan delivered specifically to recover
        # a terminal positional miss, starts a clean terminal state.
        if not same_active_goal or replacing_terminal_replan:
            self._clear_goal_completion()
            self._reset_terminal_goal_state()

        command: Optional[VelocityCommand] = None
        if not completion_in_progress:
            command = self.force_zero()

        if self._completed_latched:
            state = "GOAL_REACHED"
        elif completion_in_progress and controller_enabled:
            state = self._goal_phase
        else:
            state = "GOAL_ONLY" if controller_enabled else "READY"

        return CoreTransition(
            state=state,
            goal_reached=self._completed_latched,
            command=command,
        )

    def install_path(
        self,
        path: PathGeometry,
        frame: str,
        controller_enabled: bool,
        mission_id: int,
    ) -> CoreTransition:
        """
        Install a validated multi-pose path while preserving same-goal completion.
        """
        if (
            isinstance(mission_id, bool)
            or not isinstance(mission_id, int)
            or mission_id <= 0
        ):
            raise ValueError("mission_id must be an integer greater than zero")

        if self.config.forward_only and path.has_reverse:
            raise ValueError(
                "forward_only controller received a path containing reverse motion"
            )
        if path.has_reverse and not self.config.allow_reverse:
            raise ValueError(
                "path contains reverse motion, but allow_reverse is false"
            )

        final = path.points[-1]

        # Same goal as before #
        same_active_goal = self.same_target_as_active(
            mission_id,
            frame,
            final.x,
            final.y,
            path.goal_yaw,
        )
        replacing_terminal_replan = self._terminal_replan_required

        completion_in_progress = (
            same_active_goal
            and not replacing_terminal_replan
            and (
                self._goal_phase != "APPROACH"
                or self._completed_latched
                or self._terminal_goal_captured
            )
        )

        new_direction = path.segment_directions[0]
        old_direction = self._active_direction

        self._target_generation += 1
        self._goal_signature = (
            mission_id,
            frame,
            final.x,
            final.y,
            path.goal_yaw,
        )
        self._path = path
        self._goal_only_target = None
        self._path_frame = frame
        self._progress_s = 0.0
        self._expected_progress_s = 0.0
        self._previous_segment = None
        self._aligning_to_path = False
        self._reset_tracking_error_slowdown()
        self._accepted_tracking_error = None
        self._accepted_yaw_error = None

        if completion_in_progress:
            self._pending_replan_direction = None
            self._active_direction = new_direction
        elif controller_enabled and new_direction != old_direction: # We have to change direction
            self._pending_replan_direction = new_direction
        else:
            self._pending_replan_direction = None
            self._active_direction = new_direction

        if not same_active_goal or replacing_terminal_replan:
            self._clear_goal_completion()
            self._reset_terminal_goal_state()

        if self._completed_latched:
            state = "GOAL_REACHED"
        elif completion_in_progress and controller_enabled:
            state = self._goal_phase
        elif self._pending_replan_direction is not None:
            state = "REPLAN_DIRECTION_HANDOVER"
        else:
            state = "TRACKING" if controller_enabled else "READY"

        return CoreTransition(
            state=state,
            goal_reached=self._completed_latched,
        )

    def _validate_step_input(self, data: CoreStepInput) -> None:
        values = (
            data.robot_x,
            data.robot_y,
            data.robot_yaw,
            data.measured_forward_speed,
            data.measured_lateral_speed,
            data.measured_angular_speed,
            data.dt,
            data.now_steady_s,
        )
        if not all(math.isfinite(value) for value in values):
            raise ValueError("controller step input must be finite")
        if data.dt <= 0.0:
            raise ValueError("controller step dt must be greater than zero")
        if data.now_steady_s < 0.0:
            raise ValueError("now_steady_s must be non-negative")


    # Core function #
    def step(self, data: CoreStepInput) -> CoreTransition:
        """
        Execute one deterministic controller cycle.
        """
        self._validate_step_input(data)
        # Diagnostics must describe this exact cycle. Early-return states that
        # do not accept a progress-gated projection intentionally publish NaN.
        self._accepted_tracking_error = None
        self._accepted_yaw_error = None

        # Should we change direction #
        if self._goal_only_target is None:
            handover = self._handle_replan_direction_handover(data)
            if handover is not None:
                return handover

        # A goal only plan #
        goal_only = self._goal_only_target
        if goal_only is not None:
            return self._handle_goal_only(goal_only, data)

        # No path avail #
        path = self._path
        if path is None:
            return CoreTransition(
                state="WAITING_FOR_PATH",
                goal_reached=False,
                command=self.force_zero(),
            )

        # Once terminal capture has started, ordinary path projection/Pure
        # Pursuit is intentionally bypassed. This prevents a small braking
        # overshoot from making the controller chase an already-consumed path
        # endpoint again.
        if self._terminal_goal_captured:
            final_point = path.points[-1]
            return self._handle_terminal_goal(
                final_point,
                path.goal_yaw,
                data,
            )

        # Find the next reachable direction-change boundary first. While
        # travelling in the current direction, progress prediction/projection
        # must never cross that cusp.
        cusp = path.next_cusp(
            self._progress_s,
            self._active_direction,
        )
        progress_ceiling = cusp.s if cusp is not None else path.length

        # Where we are in the path #
        initial_projection = self._previous_segment is None

        if initial_projection:
            minimum_projection_s = 0.0
            maximum_projection_s = min(
                progress_ceiling,
                self.config.initial_projection_max_s,
            )
            self._expected_progress_s = 0.0

        else:
            measured_progress_speed = (
                abs(data.measured_forward_speed)
                if data.odometry_valid
                else 0.0
            )

            # Predict only ONE control cycle ahead from the last accepted
            # geometric progress. Do not integrate the previous prediction:
            # doing so lets odometry disagreement accumulate until the hard
            # association window drifts away from the robot.
            self._expected_progress_s = min(
                progress_ceiling,
                self._progress_s + measured_progress_speed * data.dt,
            )

            minimum_projection_s, maximum_projection_s = (
                projection_progress_window(
                    self._expected_progress_s,
                    path.length,
                    self.config.projection_localization_margin,
                    self.config.projection_backward_margin,
                )
            )

            # The active travel direction cannot project beyond its next cusp.
            maximum_projection_s = min(
                maximum_projection_s,
                progress_ceiling,
            )

        # This is an internal invariant. A bad interval is a controller bug,
        # not a tunable path-association failure.
        if minimum_projection_s > maximum_projection_s + 1.0e-12:
            raise ValueError(
                "invalid projection window: minimum %.3f m exceeds maximum %.3f m"
                % (
                    minimum_projection_s,
                    maximum_projection_s,
                )
            )

        # Robot projection along the admissible path interval #
        projection = path.project(
            data.robot_x,
            data.robot_y,
            min_s=minimum_projection_s,
            max_s=maximum_projection_s,
        )

        # Projection is problematic or robot too far apart #
        if (projection is None or projection.distance > self.config.max_path_deviation):
            unrestricted = path.project(data.robot_x, data.robot_y)

            # Robot close to the path but tracking is lost #
            if (unrestricted is not None and unrestricted.distance <= self.config.max_path_deviation):
                return CoreTransition(
                    state="PROJECTION_LOST",
                    goal_reached=False,
                    command=self.force_zero(),
                    reason=(
                        "No path projection is plausible in "
                        "s=[%.3f, %.3f] m; unrestricted nearest is "
                        "s=%.3f m at %.3f m"
                        % (
                            minimum_projection_s,
                            maximum_projection_s,
                            unrestricted.s,
                            unrestricted.distance,
                        )
                    ),
                )
            else:
                nearest_distance = (unrestricted.distance if unrestricted is not None else float("inf"))

                # Else too far #
                return CoreTransition(
                    state="PATH_DEVIATION",
                    goal_reached=False,
                    command=self.force_zero(),
                    fault_code="PATH_DEVIATION",
                    reason=(
                        "Robot is %.2f m from the path (limit %.2f m)"
                        % (nearest_distance, self.config.max_path_deviation)
                    ),
                )
        # Valid projection exist #

        # This is the exact path-association error trusted by progress gating,
        # path-deviation safety, and tracking-error slowdown below.
        self._accepted_tracking_error = float(projection.distance)

        # Diagnostic only: compare to the explicit physical path yaw at the
        # SAME progress-gated projection as the XY error. In reverse, do not
        # add pi: planner yaw and robot TF yaw are both physical body headings.
        # For A* paths that omit orientation, do not fabricate a yaw error from
        # the XY segment tangent or the terminal desired orientation.
        yaw_segment = projection.segment_index
        if (path.points[yaw_segment].yaw is not None
                and path.points[yaw_segment + 1].yaw is not None):
            planned_yaw = path.sample(projection.s).yaw
            self._accepted_yaw_error = normalize_angle(
                planned_yaw - data.robot_yaw
            )

        # Set vars #
        self._previous_segment = projection.segment_index

        projected_progress = min(
            projection.s,
            progress_ceiling,
        )

        # Accepted geometric progress is monotonic within the active path.
        self._progress_s = max(
            self._progress_s,
            projected_progress,
        )

        # Re-anchor the one-cycle predictor after EVERY accepted projection.
        # This keeps the hard association gate local to the latest trustworthy
        # geometry instead of accumulating odometry error over many cycles.
        self._expected_progress_s = self._progress_s

        # Handle direction change #
        cusp = path.next_cusp(self._progress_s, self._active_direction)
        if cusp is not None:
            cusp_transition = self._handle_cusp_if_reached(cusp, data)
            if cusp_transition is not None:
                return cusp_transition

        final_point = path.points[-1]
        goal_distance = math.hypot(
            data.robot_x - final_point.x,
            data.robot_y - final_point.y,
        )

        # Goal completion has its own along-path gate. Do not couple this to
        # lookahead tuning: lookahead controls tracking, while this check proves
        # that execution has progressed sufficiently close to the path end.
        remaining_path_distance = max(
            0.0,
            path.length - self._progress_s,
        )
        near_path_end = (
            remaining_path_distance
            <= self.config.goal_path_progress_tolerance
        )

        # Strict terminal capture normally happens inside the position tolerance.
        # There is one defensive fallback: if the path itself is exhausted and the
        # robot has already stopped, capture terminal handling anyway so APP can
        # either perform its bounded local correction or ask global planner for recovery
        # instead of deadlocking at zero speed just outside the 10 cm circle.
        stopped_at_exhausted_path = (
            cusp is None
            and near_path_end
            and remaining_path_distance <= self.config.goal_position_tolerance
            and self._goal_motion_is_stopped(data)
        )

        if (
            cusp is None
            and near_path_end
            and (
                goal_distance <= self.config.goal_position_tolerance
                or stopped_at_exhausted_path
            )
        ):
            self._terminal_goal_captured = True
            return self._handle_terminal_goal(
                final_point,
                path.goal_yaw,
                data,
            )

        # Not in terminal handling yet. Clear only completion/yaw dwell evidence;
        # terminal capture itself is sticky and is reset only by explicit target
        # replacement/restart logic.
        self._clear_goal_completion()

        speed_for_lookahead = (data.measured_forward_speed if data.odometry_valid else self._last_linear_command)

        # Do not simply chase the next planner point. Path-point spacing depends on #
        # planner sampling density, not on what makes a good control target.        #
        lookahead = clamp(
            self.config.lookahead_distance
            + self.config.lookahead_time * abs(speed_for_lookahead),
            self.config.min_lookahead_distance,
            self.config.max_lookahead_distance,
        )

        stop_s = cusp.s if cusp is not None else path.length # Max stop tracking point in path
        target_s = min(self._progress_s + lookahead, stop_s) # Target

        # Interpolate 1D -> 2D #
        target = path.sample(target_s)

        curvature, local_x, local_y = pure_pursuit_curvature(
            data.robot_x,
            data.robot_y,
            data.robot_yaw,
            target.x,
            target.y,
        )
        if not all(math.isfinite(value) for value in (curvature, local_x, local_y)):
            raise ValueError("Pure Pursuit produced non-finite curvature/target coordinates")

        bearing = math.atan2(local_y, local_x)
        heading_error = (
            normalize_angle(bearing - math.pi)
            if self._active_direction < 0
            else normalize_angle(bearing)
        )

        # Planner-agnostic policy: when automatic heading alignment is disabled,
        # avoid inventing any in-place rotation. Compare the robot orientation
        # against the planned pose *at current progress* (not lookahead bearing).
        # A grid A* path with missing yaw uses the segment tangent instead.
        if not (self.config.enable_auto_heading_alignment
                and self.config.rotate_to_path_heading):
            self._aligning_to_path = False
            reference_yaw = path.sample(self._progress_s).yaw
            pose_heading_error = abs(normalize_angle(reference_yaw - data.robot_yaw))
            if pose_heading_error > self.config.max_path_heading_error:
                return CoreTransition(
                    state="HEADING_ERROR_REPLAN_REQUIRED",
                    goal_reached=False,
                    command=self._bounded_command(0.0, 0.0, data.dt),
                    reason=(
                        "Path pose yaw error %.1f deg exceeds %.1f deg; "
                        "automatic heading alignment disabled"
                        % (math.degrees(pose_heading_error),
                           math.degrees(self.config.max_path_heading_error))
                    ),
                )

        # Should we align to path or follow Pursuit controller #
        absolute_heading_error = abs(heading_error)
        if (not self.config.rotate_to_path_heading
                or not self.config.enable_auto_heading_alignment):
            self._aligning_to_path = False

        # We are aligning already - should we change the state? #
        elif self._aligning_to_path:

            # Stop align #
            if (absolute_heading_error <= self.config.rotate_to_path_heading_exit_threshold):
                self._aligning_to_path = False

        # Start align #
        elif (absolute_heading_error > self.config.rotate_to_path_heading_enter_threshold):
                self._aligning_to_path = True

        # Keep aligning #
        if self._aligning_to_path:
            # The ROS wrapper must first stop, confirm fresh odometry and
            # collision-check the complete footprint rotation. Pure core has
            # no knowledge of the live occupancy grid.
            alignment_target_yaw = normalize_angle(data.robot_yaw + heading_error)
            if not data.alignment_execution_allowed:
                return CoreTransition(
                    state="WAITING_FOR_ALIGNMENT_SAFETY",
                    goal_reached=False,
                    command=self._bounded_command(0.0, 0.0, data.dt),
                    alignment_target_yaw=alignment_target_yaw,
                )
            angular_target = clamp(
                self.config.path_heading_kp * heading_error,
                -self.config.max_angular_velocity,
                self.config.max_angular_velocity,
            )
            command = self._bounded_command(0.0, angular_target, data.dt)

            return CoreTransition(
                state="ALIGNING_TO_PATH",
                goal_reached=False,
                command=command,
                alignment_target_yaw=alignment_target_yaw,
            )
        # Follow path using Pursuit #
        else:

            stopping_point = (path.points[cusp.point_index] if cusp is not None else final_point)
            stopping_distance_euclidean = math.hypot(
                data.robot_x - stopping_point.x,
                data.robot_y - stopping_point.y,
            )
            remaining_stop_path_distance = max(
                0.0,
                stop_s - self._progress_s,
            )

            if cusp is None:
                # FINAL GOAL:
                # Keep the existing overshoot-safe rule. Path progress and direct
                # XY distance must both still provide room to travel; once the
                # endpoint is consumed, overshooting G must not create fresh
                # forward/reverse travel distance.
                stopping_distance = max(
                    0.0,
                    min(
                        remaining_stop_path_distance,
                        stopping_distance_euclidean,
                    ),
                )
                usable_stopping_distance = max(
                    0.0,
                    stopping_distance
                    - 0.5 * self.config.goal_position_tolerance,
                )
            else:
                # DIRECTION-CHANGE CUSP:
                # Path arc length remains the primary progress measure, but it is
                # not sufficient when the robot has lateral tracking error.
                #
                # The path term preserves normal along-path braking and avoids
                # reacting early to a future cusp that is geometrically nearby on
                # a looping path.
                path_braking_distance = max(
                    0.0,
                    remaining_stop_path_distance
                    - 0.5 * self.config.cusp_position_tolerance,
                )
                #
                # The XY guard measures only the distance still required to ENTER
                # the physical cusp region. This prevents the speed profile from
                # reaching zero while the robot is still outside the same
                # cusp_position_tolerance used by _handle_cusp_if_reached().
                xy_distance_to_cusp_region = max(
                    0.0,
                    stopping_distance_euclidean
                    - self.config.cusp_position_tolerance,
                )
                #
                # Both constraints must be satisfied before zero speed is allowed.
                # This is the boundary-aware combination:
                #   - follow remaining path arc when it is the limiting distance;
                #   - keep moving gently when lateral error leaves the robot
                #     physically outside the cusp region.
                usable_stopping_distance = max(
                    path_braking_distance,
                    xy_distance_to_cusp_region,
                )

            curvature_for_speed = self._tracking_curvature_for_speed(
                path, projection.segment_index, curvature
            )
            speed_magnitude = self._bounded_tracking_speed(
                curvature_for_speed,
                usable_stopping_distance,
                self._active_direction,
                projection.distance,
            )

            final_command_speed_limit: Optional[float] = None
            if cusp is None:
                # ``stopping_distance`` is min(remaining path s, direct goal
                # XY), so either trusted indication of endpoint proximity can
                # activate the conservative final-goal speed limit.
                speed_magnitude = min(
                    speed_magnitude,
                    self._goal_approach_speed_limit(stopping_distance),
                )

                # The planned profile above normally reaches the configured cap
                # smoothly at the boundary. This final envelope guarantees that
                # a localization jump or newly installed path cannot leave an
                # above-cap command active inside the approach region.
                if (
                    stopping_distance
                    <= self.config.goal_approach_speed_limit_distance
                ):
                    final_command_speed_limit = (
                        self.config.goal_approach_max_velocity
                    )

            linear_target, angular_target = self._tracking_velocity_targets(
                path, projection.s, projection.segment_index,
                data, speed_magnitude, curvature,
            )
            command = self._bounded_command(
                linear_target,
                angular_target,
                data.dt,
                linear_speed_limit=final_command_speed_limit,
            )

            return CoreTransition(
                state=(
                    "TRACKING_REVERSE"
                    if self._active_direction < 0
                    else "TRACKING_FORWARD"
                ),
                goal_reached=False,
                command=command,
            )

    ################
    # Core Helpers #
    ################
    def _direction_change_stop_confirmed(
        self,
        context: tuple[object, ...],
        data: CoreStepInput,
        *,
        dwell_time: Optional[float] = None,
        min_odom_samples: Optional[int] = None,
    ) -> bool:
        """Confirm a stop using dwell time and distinct odometry timestamps.

        Cusp/replan handovers use the direction-change defaults. Terminal
        recovery reuses the same evidence tracker with its own safety settings.
        """
        required_dwell = (
            self.config.direction_change_stop_dwell_time
            if dwell_time is None
            else dwell_time
        )
        required_samples = (
            self.config.direction_change_min_odom_samples
            if min_odom_samples is None
            else min_odom_samples
        )

        if self._direction_change_stop_context != context:
            self._reset_direction_change_stop_confirmation()
            self._direction_change_stop_context = context

        sample_ns = data.odom_sample_ns
        if not data.odometry_valid or sample_ns is None:
            self._direction_change_stop_start_s = None
            self._direction_change_stop_sample_count = 0
            self._direction_change_stop_last_odom_ns = None
            return False

        last_sample_ns = self._direction_change_stop_last_odom_ns
        if last_sample_ns is None or sample_ns > last_sample_ns:
            if self._direction_change_stop_start_s is None:
                self._direction_change_stop_start_s = data.now_steady_s
            self._direction_change_stop_sample_count += 1
            self._direction_change_stop_last_odom_ns = sample_ns

        if self._direction_change_stop_start_s is None:
            return False

        dwell = data.now_steady_s - self._direction_change_stop_start_s
        return (
            dwell >= required_dwell
            and self._direction_change_stop_sample_count
            >= required_samples
        )

    def alignment_stop_confirmed(self, data: CoreStepInput) -> bool:
        """Reuse existing fresh-odometry stop+dwell evidence for path alignment."""
        stopped = motion_is_stopped(
            data.measured_forward_speed, data.measured_lateral_speed,
            data.measured_angular_speed, self._last_linear_command,
            self._last_angular_command, self.config.cusp_speed_tolerance,
            self.config.cusp_angular_speed_tolerance,
        )
        if not stopped:
            if (self._direction_change_stop_context is not None and
                    self._direction_change_stop_context[0] == "alignment"):
                self._reset_direction_change_stop_confirmation()
            return False
        return self._direction_change_stop_confirmed(
            ("alignment", self._target_generation), data
        )

    def _handle_replan_direction_handover(
        self, data: CoreStepInput
    ) -> Optional[CoreTransition]:

        pending_direction = self._pending_replan_direction

        if pending_direction is None:
            # Only clear stop evidence owned by a replan handover #
            # Do not destroy an active cusp stop confirmation.    #
            if (self._direction_change_stop_context is not None and self._direction_change_stop_context[0] == "replan"):
                self._reset_direction_change_stop_confirmation()

            return None

        stopped = motion_is_stopped(
            data.measured_forward_speed,
            data.measured_lateral_speed,
            data.measured_angular_speed,
            self._last_linear_command,
            self._last_angular_command,
            self.config.cusp_speed_tolerance,
            self.config.cusp_angular_speed_tolerance,
        )

        # We have to stop first #
        if not stopped:
            self._reset_direction_change_stop_confirmation() # reset timers
            return CoreTransition(
                state="REPLAN_DIRECTION_HANDOVER",
                goal_reached=False,
                command=self._bounded_command(0.0, 0.0, data.dt),
            )

        # Robot is stopped - switch to new direction #
        context = ("replan", self._target_generation, pending_direction)
        if not self._direction_change_stop_confirmed(context, data): # Do we stopped long enough

            # Request again zero #
            return CoreTransition(
                state="REPLAN_DIRECTION_HANDOVER",
                goal_reached=False,
                command=self._bounded_command(0.0, 0.0, data.dt),
            )

        # Already stopped #
        command = self.force_zero()
        self._active_direction = pending_direction
        self._pending_replan_direction = None
        self._aligning_to_path = False
        self._reset_direction_change_stop_confirmation() # Reset timers 

        return CoreTransition(
            state="DIRECTION_CHANGE",
            goal_reached=False,
            command=command,
        )

    def _goal_motion_is_stopped(self, data: CoreStepInput) -> bool:
        return (
            data.odometry_valid
            and motion_is_stopped(
                data.measured_forward_speed,
                data.measured_lateral_speed,
                data.measured_angular_speed,
                self._last_linear_command,
                self._last_angular_command,
                self.config.goal_stop_speed_tolerance,
                self.config.goal_stop_angular_speed_tolerance,
            )
        )

    def _terminal_recovery_heading_error(
        self,
        goal: PathPoint,
        data: CoreStepInput,
        direction: int,
    ) -> float:
        bearing = math.atan2(
            goal.y - data.robot_y,
            goal.x - data.robot_x,
        )
        desired_body_yaw = (
            bearing
            if direction > 0
            else normalize_angle(bearing + math.pi)
        )
        return normalize_angle(desired_body_yaw - data.robot_yaw)

    def _choose_terminal_recovery_direction(
        self,
        goal: PathPoint,
        data: CoreStepInput,
    ) -> int:
        forward_error = self._terminal_recovery_heading_error(
            goal,
            data,
            1,
        )

        if not self.config.allow_reverse:
            return 1

        reverse_error = self._terminal_recovery_heading_error(
            goal,
            data,
            -1,
        )

        return -1 if abs(reverse_error) < abs(forward_error) else 1

    def _terminal_replan_transition(
        self,
        goal_distance: float,
        reason: Optional[str] = None,
    ) -> CoreTransition:
        resolved_reason = reason or self._terminal_replan_reason
        if resolved_reason is None:
            resolved_reason = (
                "Terminal XY error is %.3f m, beyond APP local-recovery "
                "limit %.3f m; holding zero and requesting a fresh global planner plan"
                % (
                    goal_distance,
                    self.config.terminal_position_recovery_max_distance,
                )
            )

        self._reset_terminal_recovery_attempt()
        self._terminal_replan_required = True
        self._terminal_replan_reason = resolved_reason
        self._clear_goal_completion()

        return CoreTransition(
            state="TERMINAL_REPLAN_REQUIRED",
            goal_reached=False,
            command=self.force_zero(),
            reason=resolved_reason,
            request_replan=True,
        )

    def _request_terminal_replan(
        self,
        goal_distance: float,
        data: CoreStepInput,
        reason: Optional[str] = None,
    ) -> CoreTransition:
        """Latch a replan request, stopping physically before emitting it."""
        resolved_reason = reason or self._terminal_replan_reason
        if resolved_reason is None:
            resolved_reason = (
                "Terminal XY error is %.3f m, beyond APP local-recovery "
                "limit %.3f m; holding zero and requesting a fresh global planner plan"
                % (
                    goal_distance,
                    self.config.terminal_position_recovery_max_distance,
                )
            )

        self._reset_terminal_recovery_attempt()
        self._terminal_replan_required = True
        self._terminal_replan_reason = resolved_reason
        self._clear_goal_completion()

        if not self._goal_motion_is_stopped(data):
            return CoreTransition(
                state="STOPPING_FOR_TERMINAL_REPLAN",
                goal_reached=False,
                command=self._bounded_command(0.0, 0.0, data.dt),
                reason=resolved_reason,
            )

        return self._terminal_replan_transition(
            goal_distance,
            resolved_reason,
        )

    def _terminal_recovery_watchdog_reason(
        self,
        data: CoreStepInput,
        goal_distance: float,
        *,
        monitor_progress: bool,
    ) -> Optional[str]:
        """Return a replan reason if the bounded recovery stops making sense."""
        start_s = self._terminal_recovery_start_s
        if start_s is None:
            raise ValueError("terminal recovery watchdog was not initialized")

        elapsed = data.now_steady_s - start_s
        if elapsed < 0.0:
            raise ValueError("steady time moved backwards during terminal recovery")

        if elapsed >= self.config.terminal_position_recovery_timeout:
            return (
                "Terminal local recovery exceeded its %.3f s hard timeout "
                "with %.3f m XY error; holding zero and requesting a fresh "
                "global planner plan"
                % (
                    self.config.terminal_position_recovery_timeout,
                    goal_distance,
                )
            )

        if not monitor_progress:
            # XY distance is not expected to improve while deliberately stopping
            # or rotating in place. Restart the progress window once translation
            # resumes; the hard timeout above remains active throughout.
            self._terminal_recovery_progress_reference_distance = goal_distance
            self._terminal_recovery_last_progress_s = None
            return None

        reference_distance = (
            self._terminal_recovery_progress_reference_distance
        )
        last_progress_s = self._terminal_recovery_last_progress_s
        if reference_distance is None or last_progress_s is None:
            self._terminal_recovery_progress_reference_distance = goal_distance
            self._terminal_recovery_last_progress_s = data.now_steady_s
            return None

        improvement = reference_distance - goal_distance
        if improvement >= self.config.terminal_position_recovery_min_progress:
            self._terminal_recovery_progress_reference_distance = goal_distance
            self._terminal_recovery_last_progress_s = data.now_steady_s
            return None

        no_progress_elapsed = data.now_steady_s - last_progress_s
        if no_progress_elapsed < 0.0:
            raise ValueError(
                "steady time moved backwards during terminal recovery progress check"
            )

        if (
            no_progress_elapsed
            >= self.config.terminal_position_recovery_progress_timeout
        ):
            return (
                "Terminal local recovery failed to reduce XY error by %.3f m "
                "within %.3f s (reference %.3f m, current %.3f m); holding "
                "zero and requesting a fresh global planner plan"
                % (
                    self.config.terminal_position_recovery_min_progress,
                    self.config.terminal_position_recovery_progress_timeout,
                    reference_distance,
                    goal_distance,
                )
            )

        return None

    def _handle_terminal_position_recovery(
        self,
        goal: PathPoint,
        goal_yaw: float,
        data: CoreStepInput,
        goal_distance: float,
    ) -> CoreTransition:
        """
        Correct a small terminal XY miss after a verified stop.

        This is intentionally bounded and slow. It is not a replacement planner:
        larger errors are delegated back to GlobalPlanManager/global planner.
        """
        del goal_yaw  # final yaw is handled only after strict XY recovery

        if goal_distance > self.config.terminal_position_recovery_max_distance:
            return self._request_terminal_replan(goal_distance, data)

        # A recovery attempt is counted only when its stop confirmation has
        # completed and local translation is actually authorized. If the final
        # yaw maneuver later leaves the strict XY circle again, the next attempt
        # consumes another slot instead of silently restarting forever.
        if (
            not self._terminal_local_recovery_active
            and self._terminal_recovery_attempt_count
            >= self.config.terminal_position_recovery_max_attempts
        ):
            return self._request_terminal_replan(
                goal_distance,
                data,
                (
                    "Terminal XY recovery exhausted %d local attempts with "
                    "%.3f m XY error; holding zero and requesting a fresh "
                    "global planner plan"
                    % (
                        self.config.terminal_position_recovery_max_attempts,
                        goal_distance,
                    )
                ),
            )

        # Start the hard recovery watchdog on the FIRST terminal-recovery
        # cycle, before the initial STOPPING_AT_GOAL / stop-confirmation phase.
        # This makes terminal_position_recovery_timeout an actual bound on the
        # complete local XY-recovery attempt rather than only on motion after
        # the initial stop has already been confirmed.
        if self._terminal_recovery_start_s is None:
            self._terminal_recovery_start_s = data.now_steady_s
            self._terminal_recovery_progress_reference_distance = goal_distance
            self._terminal_recovery_last_progress_s = None

        # Enter local recovery only from a verified physical stop. This prevents
        # forward overshoot from immediately turning into a reverse command.
        if not self._terminal_local_recovery_active:
            watchdog_reason = self._terminal_recovery_watchdog_reason(
                data,
                goal_distance,
                monitor_progress=False,
            )
            if watchdog_reason is not None:
                return self._request_terminal_replan(
                    goal_distance,
                    data,
                    watchdog_reason,
                )

            if not self._goal_motion_is_stopped(data):
                if (
                    self._direction_change_stop_context is not None
                    and self._direction_change_stop_context[0]
                    == "terminal_recovery"
                ):
                    self._reset_direction_change_stop_confirmation()
                return CoreTransition(
                    state="STOPPING_AT_GOAL",
                    goal_reached=False,
                    command=self._bounded_command(0.0, 0.0, data.dt),
                )

            context = ("terminal_recovery", self._target_generation)
            if not self._direction_change_stop_confirmed(
                context,
                data,
                dwell_time=(
                    self.config.terminal_position_recovery_stop_dwell_time
                ),
                min_odom_samples=(
                    self.config.terminal_position_recovery_min_odom_samples
                ),
            ):
                return CoreTransition(
                    state="TERMINAL_RECOVERY_STOP_CONFIRMING",
                    goal_reached=False,
                    command=self._bounded_command(0.0, 0.0, data.dt),
                )

            self._reset_direction_change_stop_confirmation()
            self._terminal_recovery_attempt_count += 1
            self._terminal_local_recovery_active = True
            self._terminal_recovery_direction = (
                self._choose_terminal_recovery_direction(goal, data)
            )
            self._terminal_recovery_progress_reference_distance = goal_distance
            self._terminal_recovery_last_progress_s = None
            self.force_zero()

        direction = self._terminal_recovery_direction
        if direction not in (-1, 1):
            raise ValueError("terminal recovery direction is invalid")

        heading_error = self._terminal_recovery_heading_error(
            goal,
            data,
            direction,
        )

        heading_outside_tolerance = (
            abs(heading_error)
            > self.config.terminal_position_recovery_heading_tolerance
        )

        # Terminal-recovery heading alignment is explicitly latched. Once the
        # robot has stopped and alignment starts, keep rotating continuously;
        # do NOT reinterpret the resulting angular motion as a reason to enter
        # STOPPING_TO_REALIGN on the next control cycle.
        if self._terminal_recovery_aligning:
            watchdog_reason = self._terminal_recovery_watchdog_reason(
                data,
                goal_distance,
                monitor_progress=False,
            )
            if watchdog_reason is not None:
                return self._request_terminal_replan(
                    goal_distance,
                    data,
                    watchdog_reason,
                )

            if heading_outside_tolerance:
                # Any previous "alignment finished" stop evidence is invalid
                # again if the heading leaves tolerance while braking/noisy.
                if (
                    self._direction_change_stop_context is not None
                    and self._direction_change_stop_context[0]
                    == "terminal_recovery_alignment_complete"
                ):
                    self._reset_direction_change_stop_confirmation()

                angular_target = clamp(
                    self.config.path_heading_kp * heading_error,
                    -self.config.max_angular_velocity,
                    self.config.max_angular_velocity,
                )
                target_yaw = normalize_angle(data.robot_yaw + heading_error)
                if not (data.terminal_rotation_execution_allowed and data.terminal_rotation_kind == "recovery"):
                    return CoreTransition(
                        state="WAITING_FOR_TERMINAL_RECOVERY_ROTATION_SAFETY",
                        goal_reached=False,
                        command=self.force_zero(),
                        alignment_target_yaw=target_yaw,
                    )
                return CoreTransition(
                    state="TERMINAL_RECOVERY_ALIGN",
                    goal_reached=False,
                    command=self._bounded_command(
                        0.0,
                        angular_target,
                        data.dt,
                    ),
                    alignment_target_yaw=target_yaw,
                )

            # Heading is inside tolerance. Stop the rotation and prove a real
            # standstill before clearing the latch and allowing translation.
            if not self._goal_motion_is_stopped(data):
                if (
                    self._direction_change_stop_context is not None
                    and self._direction_change_stop_context[0]
                    == "terminal_recovery_alignment_complete"
                ):
                    self._reset_direction_change_stop_confirmation()

                return CoreTransition(
                    state="TERMINAL_RECOVERY_STOPPING_AFTER_ALIGNMENT",
                    goal_reached=False,
                    command=self._bounded_command(0.0, 0.0, data.dt),
                )

            alignment_stop_context = (
                "terminal_recovery_alignment_complete",
                self._target_generation,
                direction,
            )
            if not self._direction_change_stop_confirmed(
                alignment_stop_context,
                data,
                dwell_time=(
                    self.config.terminal_position_recovery_stop_dwell_time
                ),
                min_odom_samples=(
                    self.config.terminal_position_recovery_min_odom_samples
                ),
            ):
                return CoreTransition(
                    state="TERMINAL_RECOVERY_ALIGNMENT_STOP_CONFIRMING",
                    goal_reached=False,
                    command=self._bounded_command(0.0, 0.0, data.dt),
                )

            self._reset_direction_change_stop_confirmation()
            self._terminal_recovery_aligning = False
            self._terminal_recovery_progress_reference_distance = goal_distance
            self._terminal_recovery_last_progress_s = None
            self.force_zero()

        # If translational recovery has drifted too far in heading, finish
        # stopping once before entering the latched rotate-in-place correction.
        if heading_outside_tolerance:
            watchdog_reason = self._terminal_recovery_watchdog_reason(
                data,
                goal_distance,
                monitor_progress=False,
            )
            if watchdog_reason is not None:
                return self._request_terminal_replan(
                    goal_distance,
                    data,
                    watchdog_reason,
                )

            if not self._goal_motion_is_stopped(data):
                return CoreTransition(
                    state="TERMINAL_RECOVERY_STOPPING_TO_REALIGN",
                    goal_reached=False,
                    command=self._bounded_command(0.0, 0.0, data.dt),
                )

            # We are now physically stopped. Enter the alignment latch once;
            # subsequent cycles rotate continuously until heading is inside
            # tolerance and standstill has been confirmed again.
            self._reset_direction_change_stop_confirmation()
            self._terminal_recovery_aligning = True
            self.force_zero()

            angular_target = clamp(
                self.config.path_heading_kp * heading_error,
                -self.config.max_angular_velocity,
                self.config.max_angular_velocity,
            )
            target_yaw = normalize_angle(data.robot_yaw + heading_error)
            if not (data.terminal_rotation_execution_allowed and data.terminal_rotation_kind == "recovery"):
                return CoreTransition(
                    state="WAITING_FOR_TERMINAL_RECOVERY_ROTATION_SAFETY",
                    goal_reached=False,
                    command=self.force_zero(),
                    alignment_target_yaw=target_yaw,
                )
            return CoreTransition(
                state="TERMINAL_RECOVERY_ALIGN",
                goal_reached=False,
                command=self._bounded_command(
                    0.0,
                    angular_target,
                    data.dt,
                ),
                alignment_target_yaw=target_yaw,
            )

        watchdog_reason = self._terminal_recovery_watchdog_reason(
            data,
            goal_distance,
            monitor_progress=True,
        )
        if watchdog_reason is not None:
            return self._request_terminal_replan(
                goal_distance,
                data,
                watchdog_reason,
            )

        # Recover to an inner target rather than braking on the strict mission
        # boundary. The resulting headroom prevents small rotate-in-place drift
        # from immediately triggering another XY correction.
        remaining_recovery_distance = max(
            0.0,
            goal_distance
            - self.config.terminal_position_recovery_target_tolerance,
        )
        speed_magnitude = min(
            self.config.terminal_position_recovery_velocity,
            math.sqrt(
                2.0
                * self.config.stopping_deceleration
                * remaining_recovery_distance
            ),
        )

        angular_target = clamp(
            self.config.terminal_recovery_heading_kp * heading_error,
            -self.config.max_angular_velocity,
            self.config.max_angular_velocity,
        )

        command = self._bounded_command(
            direction * speed_magnitude,
            angular_target,
            data.dt,
        )

        return CoreTransition(
            state=(
                "TERMINAL_RECOVERY_REVERSE"
                if direction < 0
                else "TERMINAL_RECOVERY_FORWARD"
            ),
            goal_reached=False,
            command=command,
        )

    def _handle_terminal_goal(
        self,
        goal: PathPoint,
        goal_yaw: float,
        data: CoreStepInput,
    ) -> CoreTransition:
        # Terminal handling bypasses ordinary Pure Pursuit path tracking, so
        # tracking-error slowdown is no longer an active speed constraint.
        self._reset_tracking_error_slowdown()

        goal_distance = math.hypot(
            data.robot_x - goal.x,
            data.robot_y - goal.y,
        )

        if not math.isfinite(goal_distance):
            raise ValueError("terminal goal distance is non-finite")

        # A previous large-miss decision is sticky until a new authoritative
        # plan replaces this target.
        if self._terminal_replan_required:
            return self._request_terminal_replan(
                goal_distance,
                data,
                self._terminal_replan_reason,
            )

        # Once local recovery is active, continue to the inner target instead of
        # abandoning translation immediately on the outer 10 cm success circle.
        # This is the positional headroom that breaks yaw/recovery boundary chatter.
        if self._terminal_local_recovery_active:
            if (
                goal_distance
                <= self.config.terminal_position_recovery_target_tolerance
            ):
                watchdog_reason = self._terminal_recovery_watchdog_reason(
                    data,
                    goal_distance,
                    monitor_progress=False,
                )
                if watchdog_reason is not None:
                    return self._request_terminal_replan(
                        goal_distance,
                        data,
                        watchdog_reason,
                    )

                if not self._goal_motion_is_stopped(data):
                    return CoreTransition(
                        state="STOPPING_AFTER_TERMINAL_RECOVERY",
                        goal_reached=False,
                        command=self._bounded_command(0.0, 0.0, data.dt),
                    )

                # Reset only the per-attempt motion/watchdog state. The attempt
                # counter survives until the complete terminal goal is reset.
                self._reset_terminal_recovery_attempt()
                return self._handle_goal(data, goal_yaw)

            return self._handle_terminal_position_recovery(
                goal,
                goal_yaw,
                data,
                goal_distance,
            )

        # Strict position is required before settling and authoritative success.
        if goal_distance <= self.config.goal_position_tolerance:
            return self._handle_goal(data, goal_yaw)

        # Positional hysteresis applies only while final yaw motion is still in
        # progress. It lets an already-started rotation and its commanded stop
        # finish despite small map/TF XY noise, but it can never authorize dwell
        # or GOAL_REACHED outside goal_position_tolerance.
        yaw_alignment_may_finish = (
            goal_distance <= self.config.goal_position_realign_tolerance
            and (
                self._goal_phase == "ALIGNING_GOAL_YAW"
                or (
                    self._goal_phase == "STOPPING_AFTER_ALIGNMENT"
                    and not self._goal_motion_is_stopped(data)
                )
            )
        )
        if yaw_alignment_may_finish:
            return self._handle_goal(data, goal_yaw)

        # We are outside strict success accuracy and no permitted yaw maneuver is
        # still in progress. Invalidate final dwell evidence, then perform the
        # bounded inner-target correction or delegate a larger miss to global planner.
        self._clear_goal_completion()

        if (
            goal_distance
            > self.config.terminal_position_recovery_max_distance
        ):
            return self._request_terminal_replan(goal_distance, data)

        return self._handle_terminal_position_recovery(
            goal,
            goal_yaw,
            data,
            goal_distance,
        )

    def _handle_goal(
        self,
        data: CoreStepInput,
        goal_yaw: float,
    ) -> CoreTransition:
        """
        Goal state machine
        """

        self._aligning_to_path = False

        yaw_error = normalize_angle(goal_yaw - data.robot_yaw)
        if not math.isfinite(yaw_error):
            raise ValueError("goal-yaw control produced a non-finite error")

        stopped = self._goal_motion_is_stopped(data)
        absolute_yaw_error = abs(yaw_error)

        yaw_aligned = absolute_yaw_error <= self.config.goal_yaw_tolerance
        yaw_realign_required = (absolute_yaw_error > self.config.goal_yaw_realign_tolerance)

        # Strict completion: the wider yaw realignment hysteresis must NEVER
        # qualify an already-latched GOAL_REACHED as still within tolerance.
        completion_yaw_ok = (not self.config.rotate_to_goal or yaw_aligned)

        # Goal reached #
        if self._completed_latched:
            if stopped and completion_yaw_ok:
                return CoreTransition(
                    state="GOAL_REACHED",
                    goal_reached=True,
                    command=self.force_zero(),
                )
            self._clear_goal_completion() # Reset timers and not completion latched

        # Find next phase #
        self._goal_phase, action = goal_completion_step(
            self._goal_phase,
            stopped,
            yaw_aligned,
            yaw_realign_required,
            self.config.rotate_to_goal,
        )

        if action == "ALIGN":
            self._goal_dwell_start_s = None

            # Wait for a fresh stopped+footprint-sweep authorization before any
            # final-goal yaw command. Goal-only paths use the same gate.
            if not (data.terminal_rotation_execution_allowed and data.terminal_rotation_kind == "goal"):
                return CoreTransition(
                    state="WAITING_FOR_GOAL_ROTATION_SAFETY",
                    goal_reached=False,
                    command=self.force_zero(),
                    alignment_target_yaw=normalize_angle(goal_yaw),
                )

            # Estimate angular vel #
            angular_target = goal_yaw_angular_target(
                yaw_error,
                self.config.goal_yaw_kp,
                self.config.max_angular_velocity,
                self.config.max_angular_acceleration,
            )
            return CoreTransition(
                state="ALIGNING_GOAL_YAW",
                goal_reached=False,
                command=self._bounded_command(0.0, angular_target, data.dt),
                alignment_target_yaw=normalize_angle(goal_yaw),
            )

        if action == "STOP":
            self._goal_dwell_start_s = None

            return CoreTransition(
                state=self._goal_phase,
                goal_reached=False,
                command=self._bounded_command(0.0, 0.0, data.dt),
            )

        if action != "SETTLE":
            raise ValueError(f"unknown goal-completion action {action!r}")

        # Already stopped #
        command = self.force_zero()
        if self._goal_dwell_start_s is None: # Start timer
            self._goal_dwell_start_s = data.now_steady_s

        # Stop more #
        dwell_elapsed = data.now_steady_s - self._goal_dwell_start_s
        if dwell_elapsed < self.config.goal_dwell_time:
            return CoreTransition(
                state="SETTLING_AT_GOAL",
                goal_reached=False,
                command=command,
            )

        # dwell ok #
        self._completed_latched = True

        return CoreTransition(
            state="GOAL_REACHED",
            goal_reached=True,
            command=command,
            request_disable=self.config.auto_disable_at_goal,
        )

    def _handle_goal_only(
        self,
        target: PathPoint,
        data: CoreStepInput,
    ) -> CoreTransition:
        """
        Execute a manager-authorized one-pose target.

        Goal-only admission proves that translation was already complete when the
        manager published the target, so APP never invents translation from this
        one-pose plan. If position later drifts outside the strict tolerance, stop
        first and explicitly ask the manager for a translational recovery plan.
        """
        if target.yaw is None:
            raise ValueError("goal-only target has no usable yaw")

        position_error = math.hypot(
            data.robot_x - target.x,
            data.robot_y - target.y,
        )

        if position_error <= self.config.goal_position_tolerance:
            self._terminal_replan_required = False
            self._terminal_replan_reason = None
            return self._handle_goal(data, target.yaw)

        # A guarded goal-only target may finish an already-started yaw maneuver
        # inside the same positional hysteresis band as a multi-pose path. It
        # still cannot settle or report success outside the strict XY tolerance;
        # once yaw motion stops, a translational replan is requested below.
        goal_only_yaw_alignment_may_finish = (
            not self._terminal_replan_required
            and position_error <= self.config.goal_position_realign_tolerance
            and (
                self._goal_phase == "ALIGNING_GOAL_YAW"
                or (
                    self._goal_phase == "STOPPING_AFTER_ALIGNMENT"
                    and not self._goal_motion_is_stopped(data)
                )
            )
        )
        if goal_only_yaw_alignment_may_finish:
            return self._handle_goal(data, target.yaw)

        self._clear_goal_completion()

        if not self._goal_motion_is_stopped(data):
            return CoreTransition(
                state="STOPPING_FOR_GOAL_ONLY_REPLAN",
                goal_reached=False,
                command=self._bounded_command(0.0, 0.0, data.dt),
                reason=(
                    "Goal-only target drifted %.3f m from the robot; "
                    "stopping before requesting translational recovery"
                    % position_error
                ),
            )

        self._terminal_replan_required = True
        self._terminal_replan_reason = None
        return CoreTransition(
            state="GOAL_ONLY_REPLAN_REQUIRED",
            goal_reached=False,
            command=self.force_zero(),
            reason=(
                "Goal-only target is %.3f m away (strict tolerance %.3f m); "
                "requesting a fresh translational plan"
                % (
                    position_error,
                    self.config.goal_position_tolerance,
                )
            ),
            request_replan=True,
        )

    def _handle_cusp_if_reached(
        self,
        cusp: DirectionCusp,
        data: CoreStepInput,
    ) -> Optional[CoreTransition]:
        """
        Stop at a direction cusp and verify standstill before reversing.

        The robot must first enter the cusp position tolerance, then reach a true
        stopped state. The stop is confirmed using both a minimum dwell time and
        multiple fresh odometry samples. Only after that evidence is satisfied does
        the controller publish exact zero and switch to the new motion direction.
        """
        path = self._path

        assert path is not None

        cusp_point = path.points[cusp.point_index]
        distance = math.hypot(data.robot_x - cusp_point.x, data.robot_y - cusp_point.y)

        # Not close enough - normal path tracking #
        if distance > self.config.cusp_position_tolerance:
            if (
                self._direction_change_stop_context is not None
                and self._direction_change_stop_context[0] == "cusp"
            ):
                self._reset_direction_change_stop_confirmation()
            return None
        else: # Close to cusp
            stopped = motion_is_stopped(
                data.measured_forward_speed,
                data.measured_lateral_speed,
                data.measured_angular_speed,
                self._last_linear_command,
                self._last_angular_command,
                self.config.cusp_speed_tolerance,
                self.config.cusp_angular_speed_tolerance,
            )

            # Stop #
            if not stopped:
                self._reset_direction_change_stop_confirmation()
                return CoreTransition(
                    state="STOPPING_AT_CUSP",
                    goal_reached=False,
                    command=self._bounded_command(0.0, 0.0, data.dt),
                )

            # Did we stopped long enough # 
            context = (
                "cusp",
                self._target_generation,
                cusp.point_index,
                cusp.direction_after,
            )
            if not self._direction_change_stop_confirmed(context, data):
                return CoreTransition(
                    state="STOPPING_AT_CUSP",
                    goal_reached=False,
                    command=self._bounded_command(0.0, 0.0, data.dt),
                )
            else:
                command = self.force_zero()
                self._active_direction = cusp.direction_after
                self._aligning_to_path = False
                self._progress_s = min(path.length, cusp.s + 1.0e-6)
                self._expected_progress_s = cusp.s
                self._previous_segment = cusp.point_index
                self._reset_direction_change_stop_confirmation()
                return CoreTransition(
                    state="DIRECTION_CHANGE",
                    goal_reached=False,
                    command=command,
                )

    def _tracking_error_slowdown_is_active(
        self,
        tracking_error: float,
    ) -> bool:
        """Update and return the tracking-error slowdown hysteresis state."""
        if not math.isfinite(tracking_error) or tracking_error < 0.0:
            raise ValueError(
                "tracking error must be finite and non-negative"
            )

        if not self.config.tracking_error_slowdown_enabled:
            self._tracking_error_slowdown_active = False
            return False

        if self._tracking_error_slowdown_active:
            # Stay slow in the 4-5 cm deadband. Recover to normal only below
            # the lower threshold.
            if (
                tracking_error
                < self.config.tracking_error_slowdown_exit_threshold
            ):
                self._tracking_error_slowdown_active = False
        else:
            # Enter slowdown only above the upper threshold.
            if (
                tracking_error
                > self.config.tracking_error_slowdown_enter_threshold
            ):
                self._tracking_error_slowdown_active = True

        return self._tracking_error_slowdown_active

    def _goal_approach_speed_limit(self, approach_distance: float) -> float:
        """Return the deceleration-aware speed limit for the final goal.

        ``approach_distance`` is the conservative minimum of trusted remaining
        path arc length and direct final-goal XY distance.

        Outside the configured approach region, the limit follows

            v^2 = v_cap^2 + 2 * a_stop * distance_to_region

        so normal tracking reaches ``goal_approach_max_velocity`` smoothly at
        the boundary. Inside the region, the returned limit is the exact cap.
        Other curvature, tracking-error, and final-stop limits may reduce speed
        further.
        """
        if not math.isfinite(approach_distance) or approach_distance < 0.0:
            raise ValueError(
                "goal-approach distance must be finite and non-negative"
            )

        distance_to_limited_region = max(
            0.0,
            approach_distance
            - self.config.goal_approach_speed_limit_distance,
        )
        return math.sqrt(
            self.config.goal_approach_max_velocity ** 2
            + 2.0
            * self.config.stopping_deceleration
            * distance_to_limited_region
        )

    def _tracking_curvature_for_speed(
        self, path: PathGeometry, segment_index: int, pp_curvature: float,
    ) -> float:
        """Extensible steering-envelope hook. Default: classic Pure Pursuit."""
        return pp_curvature

    def _tracking_velocity_targets(
        self, path: PathGeometry, reference_s: float, segment_index: int,
        data: CoreStepInput, speed_magnitude: float, pp_curvature: float,
    ) -> tuple[float, float]:
        """Extensible path tracking law; terminal, stop and safety logic stays shared."""
        linear = self._active_direction * speed_magnitude
        angular = clamp(
            linear * pp_curvature,
            -self.config.max_angular_velocity,
            self.config.max_angular_velocity,
        )
        return linear, angular

    def _bounded_tracking_speed(
        self,
        curvature: float,
        usable_stopping_distance: float,
        direction: int,
        tracking_error: float,
    ) -> float:
        """
        Return a bounded tracking-speed magnitude.

        ``usable_stopping_distance`` is computed by the caller because final-goal
        braking and direction-cusp braking intentionally have different geometry:
        the final goal is overshoot-safe, while a cusp must also account for
        physical XY distance to its acceptance region.
        """
        if not all(
            math.isfinite(value)
            for value in (
                curvature,
                usable_stopping_distance,
                tracking_error,
            )
        ):
            raise ValueError(
                "curvature, usable stopping distance, and tracking error "
                "must be finite"
            )
        if usable_stopping_distance < 0.0:
            raise ValueError("usable stopping distance must be non-negative")
        if tracking_error < 0.0:
            raise ValueError("tracking error must be non-negative")
        if direction not in (-1, 1):
            raise ValueError("tracking direction must be -1 or +1")

        # curvature range +- 2/L -> roughly 4 meters^-1 #

        # Vel limit and clip #
        directional_limit = (
            self.config.max_forward_velocity
            if direction > 0
            else self.config.max_reverse_velocity
        )
        nominal_directional_speed = min(
            self.config.desired_linear_velocity,
            directional_limit,
        )
        speed = nominal_directional_speed

        # Two-window tracking-error regulation with hysteresis:
        #   normal -> slow only when error > enter threshold
        #   slow   -> normal only when error < exit threshold
        #
        # The band between exit and enter keeps the previous mode, preventing
        # speed chatter from TF/localization noise around the threshold.
        if self._tracking_error_slowdown_is_active(tracking_error):
            speed = min(
                speed,
                nominal_directional_speed
                * self.config.tracking_error_slowdown_speed_scale,
            )

        # Is path curved #
        absolute_curvature = abs(curvature)
        if absolute_curvature > 1.0e-4:
            speed = min(
                speed,
                self.config.max_angular_velocity / absolute_curvature,                # Pursuit equation 
                math.sqrt(self.config.max_lateral_acceleration / absolute_curvature), # lat acc
            )

        # Can I brake before the caller-defined stopping boundary? #
        speed = min(
            speed,
            math.sqrt(
                2.0
                * self.config.stopping_deceleration
                * usable_stopping_distance
            ),
        )

        # Speed mag #
        return max(0.0, speed)

    def _bounded_command(
        self,
        linear_target: float,
        angular_target: float,
        dt: float,
        *,
        linear_speed_limit: Optional[float] = None,
    ) -> VelocityCommand:
        """
        Limit commands: max,min, acceleration and lateral acceleration limits
        """
        values = (
            linear_target,
            angular_target,
            dt,
            self._last_linear_command,
            self._last_angular_command,
        )
        if not all(math.isfinite(value) for value in values):
            raise ValueError("command target/state must be finite")
        if dt <= 0.0:
            raise ValueError("command dt must be greater than zero")
        if linear_speed_limit is not None and (
            not math.isfinite(linear_speed_limit)
            or linear_speed_limit <= 0.0
        ):
            raise ValueError(
                "linear speed limit must be finite and greater than zero"
            )

        linear = limit_linear_velocity(
            self._last_linear_command,
            linear_target,
            self.config.max_linear_acceleration,
            self.config.max_linear_deceleration,
            dt,
        )
        angular = limit_angular_velocity(self._last_angular_command, angular_target, self.config.max_angular_acceleration, dt)

        if not all(math.isfinite(value) for value in (linear, angular)):
            raise ValueError("rate limiter produced a non-finite command")

        linear = clamp(linear, -self.config.max_reverse_velocity, self.config.max_forward_velocity )
        angular = clamp(angular, -self.config.max_angular_velocity, self.config.max_angular_velocity)

        if linear_speed_limit is not None:
            linear = clamp(
                linear,
                -linear_speed_limit,
                linear_speed_limit,
            )

        linear, angular = enforce_lateral_acceleration_limit(linear, angular, self.config.max_lateral_acceleration)

        if not all(math.isfinite(value) for value in (linear, angular)):
            raise ValueError("bounded command is non-finite")

        self._last_linear_command = linear
        self._last_angular_command = angular
        return VelocityCommand(linear, angular)
