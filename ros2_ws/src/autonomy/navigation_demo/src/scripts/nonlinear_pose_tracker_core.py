#!/usr/bin/env python3
"""ROS-free reverse-aware nonlinear pose tracker for navigation_demo.

Only ordinary path-following is replaced. The proven APP supervisor retains
projection gating, cusp stop confirmation, replan events, goal-only handling,
terminal-recovery and rotation-footprint safety. No Nav2 dependency.

Robot body coordinates:
  e_x = cos(yaw)*(x_ref-x) + sin(yaw)*(y_ref-y)
  e_y = -sin(yaw)*(x_ref-x) + cos(yaw)*(y_ref-y)
  e_psi = wrap(yaw_ref-yaw)

Normal path-following feedback (signed direction d = +/-1):
  V_h = V * max(0, cos(e_psi))
  v = d * clip(V_h + clip(d*k_x*e_x, -beta*V_h, V-V_h), 0, V)
  omega = |v| * d(yaw_ref)/ds + k_y*v*e_y + k_psi*sin(e_psi)
  k_psi = 2*zeta*sqrt(k_y)*|v|

The bounded negative longitudinal correction avoids self-cancelling motion
when a positive speed is permitted and |e_psi| < pi/2. It is a pragmatic
path-following adaptation, not a global stability guarantee. The arc-length
derivative increases for BOTH driving directions, so yaw feedforward uses |v|.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

from adaptive_pure_pursuit_core import (
    AdaptivePurePursuitCore, CoreStepInput, CoreTransition,
    PursuitConfig, VelocityCommand,
)
from adaptive_pure_pursuit_geometry import PathGeometry, clamp, normalize_angle


@dataclass(frozen=True)
class NonlinearPoseTrackingConfig(PursuitConfig):
    nonlinear_longitudinal_gain: float = 0.80  # 1/s
    nonlinear_lateral_gain: float = 6.00       # 1/m^2
    nonlinear_heading_damping: float = 0.90    # dimensionless (speed-scaled)
    nonlinear_min_moving_turn_radius: float = 0.45  # m; 0 disables radius constraint
    nonlinear_negative_longitudinal_limit_fraction: float = 0.50  # beta, [0,1)
    nonlinear_progress_watchdog_enabled: bool = True
    nonlinear_progress_timeout: float = 3.0   # s, steady clock
    nonlinear_progress_min_distance: float = 0.02  # m along trusted path
    nonlinear_progress_min_reference_speed: float = 0.05  # m/s speed envelope
    nonlinear_fallback_to_pure_pursuit_without_yaw: bool = True

    def validate(self) -> None:
        super().validate()
        for name in (
            'nonlinear_longitudinal_gain', 'nonlinear_lateral_gain',
            'nonlinear_heading_damping',
        ):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{name} must be finite and > 0')
        radius = self.nonlinear_min_moving_turn_radius
        if not math.isfinite(radius) or radius < 0.0:
            raise ValueError('nonlinear_min_moving_turn_radius must be finite and >= 0')
        beta = self.nonlinear_negative_longitudinal_limit_fraction
        if not math.isfinite(beta) or not 0.0 <= beta < 1.0:
            raise ValueError('nonlinear_negative_longitudinal_limit_fraction must be in [0,1)')
        if not isinstance(self.nonlinear_progress_watchdog_enabled, bool):
            raise ValueError('nonlinear_progress_watchdog_enabled must be bool')
        for name in ('nonlinear_progress_timeout',
                     'nonlinear_progress_min_distance',
                     'nonlinear_progress_min_reference_speed'):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{name} must be finite and > 0')
        if not isinstance(self.nonlinear_fallback_to_pure_pursuit_without_yaw, bool):
            raise ValueError('nonlinear_fallback_to_pure_pursuit_without_yaw must be bool')


class NonlinearPoseTrackingCore(AdaptivePurePursuitCore):
    def __init__(self, config: NonlinearPoseTrackingConfig):
        if not isinstance(config, NonlinearPoseTrackingConfig):
            raise TypeError('NonlinearPoseTrackingCore requires NonlinearPoseTrackingConfig')
        super().__init__(config)
        self._nonlinear_tracking_this_step = False
        self._tracking_speed_envelope = 0.0
        self._progress_watchdog_start_s: float | None = None
        self._progress_watchdog_start_distance = 0.0
        self._tracking_stall_reason: str | None = None

    def _reset_progress_watchdog(self) -> None:
        self._progress_watchdog_start_s = None

    def _reset_tracking_stall(self) -> None:
        self._reset_progress_watchdog()
        self._tracking_stall_reason = None
        self._reset_direction_change_stop_confirmation()

    def install_path(
        self, path: PathGeometry, frame: str, controller_enabled: bool,
        mission_id: int,
    ) -> CoreTransition:
        result = super().install_path(path, frame, controller_enabled, mission_id)
        self._reset_tracking_stall()  # Only an accepted new path releases a stall.
        return result

    def clear_target(self) -> VelocityCommand:
        command = super().clear_target()
        self._reset_tracking_stall()
        return command

    def step(self, data: CoreStepInput) -> CoreTransition:
        # Disable the moving-turn radius limiter for all other states (including
        # safely authorized goal/terminal in-place rotations).
        self._nonlinear_tracking_this_step = False
        if self._tracking_stall_reason is not None:
            self._validate_step_input(data)
            self._accepted_tracking_error = None
            self._accepted_yaw_error = None
            # Hold the current generation, brake to zero, and confirm a physical
            # standstill with multiple fresh odometry samples before requesting
            # a new planner generation. No blind re-enable on the old path.
            stopped = self._goal_motion_is_stopped(data)
            if not stopped:
                self._reset_direction_change_stop_confirmation()
            if (not stopped or not self._direction_change_stop_confirmed(
                    ('tracking_stall', self._target_generation), data)):
                return CoreTransition(
                    state='STOPPING_FOR_TRACKING_STALL', goal_reached=False,
                    command=self._bounded_command(0.0, 0.0, data.dt),
                    reason=self._tracking_stall_reason,
                )
            return CoreTransition(
                state='TRACKING_STALL_REPLAN_REQUIRED', goal_reached=False,
                command=self.force_zero(), reason=self._tracking_stall_reason,
                request_general_replan=True,
            )

        result = super().step(data)
        if (not self.config.nonlinear_progress_watchdog_enabled
                or result.state not in ('TRACKING_FORWARD', 'TRACKING_REVERSE')
                or not self._nonlinear_tracking_this_step):
            self._reset_progress_watchdog()
            return result

        path = self.path
        if path is None:  # Defensive: normal TRACKING_* requires a path.
            self._reset_progress_watchdog()
            return result
        cusp = path.next_cusp(self._progress_s, self._active_direction)
        stop_s = cusp.s if cusp is not None else path.length
        # Goal/cusp braking, stop confirmation and terminal XY recovery already
        # have dedicated logic. Never convert those intentional stops to stalls.
        remaining = max(0.0, stop_s - self._progress_s)
        exclusion = (max(0.30, self.config.cusp_position_tolerance)
                     if cusp is not None else
                     self.config.goal_approach_speed_limit_distance)
        if (self._tracking_speed_envelope <
                self.config.nonlinear_progress_min_reference_speed
                or remaining <= exclusion):
            self._reset_progress_watchdog()
            return result

        now_s = data.now_steady_s
        if (self._progress_watchdog_start_s is None
                or now_s < self._progress_watchdog_start_s
                or self._progress_s - self._progress_watchdog_start_distance
                   >= self.config.nonlinear_progress_min_distance):
            self._progress_watchdog_start_s = now_s
            self._progress_watchdog_start_distance = self._progress_s
            return result

        elapsed = now_s - self._progress_watchdog_start_s
        if elapsed >= self.config.nonlinear_progress_timeout:
            delta = self._progress_s - self._progress_watchdog_start_distance
            self._tracking_stall_reason = (
                'Nonlinear tracking made only %.3f m path progress in %.2f s '
                '(required %.3f m while speed envelope >= %.3f m/s); '
                'stopping and requesting a fresh feasible plan'
                % (delta, elapsed, self.config.nonlinear_progress_min_distance,
                   self.config.nonlinear_progress_min_reference_speed)
            )
            self._reset_direction_change_stop_confirmation()
            return CoreTransition(
                state='STOPPING_FOR_TRACKING_STALL', goal_reached=False,
                command=self._bounded_command(0.0, 0.0, data.dt),
                reason=self._tracking_stall_reason,
            )
        return result

    @staticmethod
    def _has_explicit_segment_yaw(path: PathGeometry, index: int) -> bool:
        return (path.points[index].yaw is not None
                and path.points[index + 1].yaw is not None)

    @staticmethod
    def _yaw_gradient(path: PathGeometry, index: int) -> float:
        segment_length = path.cumulative_s[index + 1] - path.cumulative_s[index]
        if segment_length <= 1e-8:
            raise ValueError('nonlinear reference segment has zero arc length')
        first = path.points[index].yaw
        second = path.points[index + 1].yaw
        if first is None or second is None:
            raise ValueError('nonlinear reference requires explicit segment yaw')
        # Endpoint coalescing can retain a separate arrival heading.
        # The segment's *physical arrival* orientation is what matters here.
        if (index == len(path.segment_directions) - 1
                and getattr(path, '_terminal_arrival_yaw', None) is not None):
            second = path._terminal_arrival_yaw
        return normalize_angle(second - first) / segment_length

    def _tracking_curvature_for_speed(
        self, path: PathGeometry, segment_index: int, pp_curvature: float,
    ) -> float:
        if not self._has_explicit_segment_yaw(path, segment_index):
            if self.config.nonlinear_fallback_to_pure_pursuit_without_yaw:
                return pp_curvature
            raise ValueError('Nonlinear tracker requires explicit path yaw')
        # Use the stronger of the geometric preview curvature and the planned
        # body curvature. This slows at upcoming bends rather than ignoring them.
        yaw_ds = self._yaw_gradient(path, segment_index)
        return max(abs(pp_curvature), abs(yaw_ds))

    def _tracking_velocity_targets(
        self, path: PathGeometry, reference_s: float, segment_index: int,
        data: CoreStepInput, speed_magnitude: float, pp_curvature: float,
    ) -> tuple[float, float]:
        if not self._has_explicit_segment_yaw(path, segment_index):
            return super()._tracking_velocity_targets(
                path, reference_s, segment_index, data, speed_magnitude, pp_curvature
            )

        self._nonlinear_tracking_this_step = True
        ref = path.sample(reference_s)
        dx = ref.x - data.robot_x
        dy = ref.y - data.robot_y
        cosine, sine = math.cos(data.robot_yaw), math.sin(data.robot_yaw)
        ex = cosine * dx + sine * dy
        ey = -sine * dx + cosine * dy
        epsi = normalize_angle(ref.yaw - data.robot_yaw)
        direction = self._active_direction
        self._tracking_speed_envelope = speed_magnitude

        # For a geometric nearest-projection reference, an arbitrarily negative
        # e_x can cancel all motion. Bound only the NEGATIVE longitudinal
        # feedback; keep positive correction and the existing speed envelope.
        # For reverse motion, express the correction in the travel direction.
        heading_speed = speed_magnitude * max(0.0, math.cos(epsi))
        beta = self.config.nonlinear_negative_longitudinal_limit_fraction
        longitudinal = clamp(
            direction * self.config.nonlinear_longitudinal_gain * ex,
            -beta * heading_speed,
            speed_magnitude - heading_speed,
        )
        linear = direction * clamp(
            heading_speed + longitudinal, 0.0, speed_magnitude,
        )

        # Correct sign for backing curves: the arc-length derivative is always
        # traversed forward in s; signed v is used for lateral correction.
        omega_ref = abs(linear) * self._yaw_gradient(path, segment_index)
        # Speed-scaled heading damping gives a better-conditioned lateral/yaw
        # error pair than a constant yaw gain: for a straight path its local
        # lateral poles scale with |v_ref| (also for negative reference speed).
        # Using |linear| makes the entire feedback vanish near a cusp/stop.
        heading_gain = (
            2.0 * self.config.nonlinear_heading_damping
            * math.sqrt(self.config.nonlinear_lateral_gain) * abs(linear)
        )
        omega = (
            omega_ref
            + self.config.nonlinear_lateral_gain * linear * ey
            + heading_gain * math.sin(epsi)
        )
        # A zero translation never generates an unplanned pivot. The physical
        # moving-radius cap below applies again after acceleration limiting.
        if abs(linear) < 1e-8:
            omega = 0.0
        return linear, clamp(omega, -self.config.max_angular_velocity,
                             self.config.max_angular_velocity)

    def _bounded_command(
        self, linear_target: float, angular_target: float, dt: float,
        *, linear_speed_limit: float | None = None,
    ) -> VelocityCommand:
        command = super()._bounded_command(
            linear_target, angular_target, dt,
            linear_speed_limit=linear_speed_limit,
        )
        radius = self.config.nonlinear_min_moving_turn_radius
        if self._nonlinear_tracking_this_step and radius > 0.0:
            # Apply constraint to ACTUAL slew-limited linear speed. Otherwise
            # initial angular acceleration could produce a zero-speed pivot.
            angular = clamp(command.angular, -abs(command.linear) / radius,
                            abs(command.linear) / radius)
            if abs(command.linear) <= 1e-8:
                angular = 0.0
            self._last_angular_command = angular
            return VelocityCommand(command.linear, angular)
        return command
