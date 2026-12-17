#!/usr/bin/env python3
"""
ROS-independent geometry utilities for the Pure Pursuit controller.
"""

from __future__ import annotations

from typing import Iterable, Optional, Sequence
from dataclasses import dataclass

from bisect import bisect_left, bisect_right
import math

#################
# Helpers/maths #
#################
def clamp(value: float, lower: float, upper: float) -> float:
    """
    Clamp *value* to the inclusive [lower, upper] interval.
    """
    if not all(math.isfinite(item) for item in (value, lower, upper)):
        raise ValueError("clamp inputs must be finite")
    if lower > upper:
        raise ValueError("clamp lower bound must not exceed upper bound")

    return max(lower, min(upper, value))


def normalize_angle(angle: float) -> float:
    """
    Normalize an angle to [-pi, pi).
    """

    return (angle + math.pi) % (2.0 * math.pi) - math.pi

def interpolate_angle(start: float, end: float, fraction: float) -> float:
    """
    Interpolate along the shortest angular displacement.
    """
    return normalize_angle(start + fraction * normalize_angle(end - start))


def quaternion_is_unset(x: float, y: float, z: float, w: float) -> bool:
    """Return True only for the exact default/absent ROS quaternion.

    An all-zero geometry_msgs/Quaternion is not a valid orientation, but it is
    the default value of an unset Pose orientation.  Forward-only paths may use
    that exact value to mean "no path yaw supplied".  Non-zero malformed
    quaternions are never treated as missing.
    """
    values = (x, y, z, w)
    if not all(math.isfinite(value) for value in values):
        return False
    return all(value == 0.0 for value in values)


def path_quaternion_to_yaw(
    x: float,
    y: float,
    z: float,
    w: float,
    max_planar_tilt_rad: float = 0.02,
) -> Optional[float]:
    """
    Return yaw from a valid near-planar PATH quaternion, else ``None``.

    Navigation path poses are part of an SE(2) contract. Their orientation must
    therefore be finite, approximately unit length, and nearly planar. A path
    quaternion with excessive roll/pitch is rejected instead of silently
    projecting malformed path geometry onto yaw.
    """
    values = (x, y, z, w, max_planar_tilt_rad)
    if not all(math.isfinite(value) for value in values):
        return None
    if max_planar_tilt_rad < 0.0:
        return None

    norm_squared = x * x + y * y + z * z + w * w
    if norm_squared < 1.0e-12:
        return None

    norm = math.sqrt(norm_squared)
    if abs(norm - 1.0) > 0.01:
        return None

    inverse_norm = 1.0 / norm
    x *= inverse_norm
    y *= inverse_norm
    z *= inverse_norm
    w *= inverse_norm

    sin_roll = 2.0 * (w * x + y * z)
    cos_roll = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sin_roll, cos_roll)

    sin_pitch = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sin_pitch)

    if abs(roll) > max_planar_tilt_rad or abs(pitch) > max_planar_tilt_rad:
        return None

    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(sin_yaw, cos_yaw)

    return yaw if math.isfinite(yaw) else None


def robot_quaternion_to_yaw(
    x: float,
    y: float,
    z: float,
    w: float,
) -> Optional[float]:
    """
    Project a valid ROBOT TF quaternion onto planar yaw.

    Robot localization TF is allowed to contain roll and pitch from terrain,
    state estimation, or map/odom alignment. Adaptive Pure Pursuit consumes only
    x/y/yaw, so roll and pitch are intentionally not rejection criteria here.

    The quaternion is still required to be:
      - finite,
      - non-zero,
      - approximately unit length.
    """
    values = (x, y, z, w)
    if not all(math.isfinite(value) for value in values):
        return None

    norm_squared = x * x + y * y + z * z + w * w
    if norm_squared < 1.0e-12:
        return None

    norm = math.sqrt(norm_squared)
    if abs(norm - 1.0) > 0.01:
        return None

    inverse_norm = 1.0 / norm
    x *= inverse_norm
    y *= inverse_norm
    z *= inverse_norm
    w *= inverse_norm

    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(sin_yaw, cos_yaw)

    return yaw if math.isfinite(yaw) else None

def motion_is_stopped(
    measured_forward_speed: float,
    measured_lateral_speed: float,
    measured_angular_speed: float,
    commanded_forward_speed: float,
    commanded_angular_speed: float,
    linear_tolerance: float,
    angular_tolerance: float,
) -> bool:

    """
    Return whether measured and commanded planar motion are near zero.
    """
    values = (
        measured_forward_speed,
        measured_lateral_speed,
        measured_angular_speed,
        commanded_forward_speed,
        commanded_angular_speed,
        linear_tolerance,
        angular_tolerance,
    )

    if not all(math.isfinite(value) for value in values):
        return False

    if linear_tolerance < 0.0 or angular_tolerance < 0.0:
        return False

    return (
        abs(measured_forward_speed) <= linear_tolerance
        and abs(measured_lateral_speed) <= linear_tolerance
        and abs(commanded_forward_speed) <= linear_tolerance
        and abs(measured_angular_speed) <= angular_tolerance
        and abs(commanded_angular_speed) <= angular_tolerance
    )

#################
# Helpers/maths #
#################

#####################
# Velocity limiters #
#####################

def limit_linear_velocity(
    current: float,
    target: float,
    max_acceleration: float,
    max_deceleration: float,
    dt: float, # 
) -> float:
    """
    Slew-limit signed linear speed without crossing through zero in one step.
    """
    # Note: The timer frequency gives you the nominal dt, but the limiter #
    # should normally receive the actual elapsed dt.                      #

    if not all(
        math.isfinite(value)
        for value in (current, target, max_acceleration, max_deceleration, dt)
    ):
        raise ValueError("linear rate-limit inputs must be finite")
    if max_acceleration < 0.0 or max_deceleration < 0.0:
        raise ValueError("linear acceleration limits must be non-negative")
    if dt <= 0.0:
        return current

    # Difference signs #
    if current * target < 0.0:

        # Max speed #
        maximum_delta = max_deceleration * dt
        if abs(current) <= maximum_delta: # It is ok to stop
            return 0.0
        else:
            return current - math.copysign(maximum_delta, current)
    else:
        # acceleration or deceleration test #
        increasing_magnitude = abs(target) > abs(current)
        rate = max_acceleration if increasing_magnitude else max_deceleration

        maximum_delta = rate * dt
        return current + clamp(target - current, -maximum_delta, maximum_delta)

def limit_angular_velocity(
    current: float, target: float, max_angular_acceleration: float, dt: float
) -> float:
    """
    Slew-limit angular velocity.
    """
    if not all(
        math.isfinite(value)
        for value in (current, target, max_angular_acceleration, dt)
    ):
        raise ValueError("angular rate-limit inputs must be finite")
    if max_angular_acceleration < 0.0:
        raise ValueError("angular acceleration limit must be non-negative")
    if dt <= 0.0:
        return current

    maximum_delta = max_angular_acceleration * dt
    return current + clamp(target - current, -maximum_delta, maximum_delta)


def enforce_lateral_acceleration_limit(
    linear_velocity: float,
    angular_velocity: float,
    max_lateral_acceleration: float,
) -> tuple[float, float]:
    """
    Enforce |v * omega| <= a_lat,max.

    If the commanded linear/angular velocity pair exceeds the lateral
    acceleration limit, reduce only linear velocity and preserve angular
    velocity.
    """
    values = (
        linear_velocity,
        angular_velocity,
        max_lateral_acceleration,
    )

    if not all(math.isfinite(value) for value in values):
        raise ValueError("lateral-acceleration limit inputs must be finite")

    if max_lateral_acceleration <= 0.0:
        raise ValueError(
            "maximum lateral acceleration must be greater than zero"
        )

    # Actual lateral acceleration of the commanded motion #
    lateral_acceleration = abs(linear_velocity * angular_velocity)

    # Command is already safe #
    if lateral_acceleration <= max_lateral_acceleration:
        return linear_velocity, angular_velocity

    # Maximum linear speed allowed at the current angular velocity #
    max_linear_velocity = (
        max_lateral_acceleration / abs(angular_velocity)
    )

    # Preserve forward/reverse direction and preserve steering #
    return (
        math.copysign(max_linear_velocity, linear_velocity),
        angular_velocity,
    )
#####################
# Velocity limiters #
#####################

# Orientation controller #
def goal_yaw_angular_target(
    yaw_error: float,
    proportional_gain: float,
    max_angular_velocity: float,
    max_angular_acceleration: float,
) -> float:
    """
    Return a bounded goal-yaw velocity that can stop in the remaining angle.
    """
    values = (
        yaw_error,
        proportional_gain,
        max_angular_velocity,
        max_angular_acceleration,
    )
    if not all(math.isfinite(value) for value in values):
        raise ValueError("goal-yaw target inputs must be finite")

    if proportional_gain <= 0.0:
        raise ValueError("goal-yaw proportional gain must be greater than zero")
    if max_angular_velocity <= 0.0:
        raise ValueError("maximum angular velocity must be greater than zero")
    if max_angular_acceleration <= 0.0:
        raise ValueError("maximum angular acceleration must be greater than zero")
    if yaw_error == 0.0:
        return 0.0

    # p-gain #
    absolute_error = abs(yaw_error)
    proportional_limit = proportional_gain * absolute_error

    # Max angular vel to stop #
    stopping_angle_limit = math.sqrt(
        2.0 * max_angular_acceleration * absolute_error
    )

    # Clip #
    magnitude = min(
        max_angular_velocity,
        proportional_limit,
        stopping_angle_limit,
    )

    # Rotation direction #
    return math.copysign(magnitude, yaw_error)

################
# Core helpers #
################

def projection_progress_window(
    expected_s: float,
    path_length: float,
    localization_margin: float,
    backward_margin: float,
) -> tuple[float, float]:
    """
    Return a bounded association window around one-cycle predicted progress.

    The controller predicts ``expected_s`` from the last accepted geometric
    progress plus one control-cycle of measured motion, then re-anchors to the
    next accepted projection. The margins therefore bound localization/path
    association uncertainty without allowing odometry error to accumulate
    indefinitely.
    """
    values = (
        expected_s,
        path_length,
        localization_margin,
        backward_margin,
    )
    if not all(math.isfinite(value) for value in values):
        raise ValueError("projection progress inputs must be finite")
    if path_length <= 0.0:
        raise ValueError("path_length must be greater than zero")
    if expected_s < 0.0 or expected_s > path_length:
        raise ValueError("expected_s must lie within the path")
    if localization_margin < 0.0 or backward_margin < 0.0:
        raise ValueError("projection margins must be non-negative")

    # expected_s -> where we are now #
    return (
        max(0.0, expected_s - backward_margin),
        min(path_length, expected_s + localization_margin),
    )

def pure_pursuit_curvature(
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    target_x: float,
    target_y: float,
) -> tuple[float, float, float]:
    """
    Return (curvature, local_x, local_y) for a lookahead target.
    Target -> next point in the path
    """
    if not all(
        math.isfinite(value)
        for value in (robot_x, robot_y, robot_yaw, target_x, target_y)
    ):
        raise ValueError("pure-pursuit pose and target inputs must be finite")

    dx = target_x - robot_x
    dy = target_y - robot_y

    # Point relative to the robot #
    cosine = math.cos(robot_yaw)
    sine = math.sin(robot_yaw)
    local_x = cosine * dx + sine * dy
    local_y = -sine * dx + cosine * dy

    distance_squared = local_x * local_x + local_y * local_y
    if not math.isfinite(distance_squared):
        raise ValueError("pure-pursuit target geometry is non-finite")
    if distance_squared < 1.0e-12:
        return 0.0, local_x, local_y

    curvature = (2.0 * local_y) / distance_squared
    if not all(math.isfinite(value) for value in (curvature, local_x, local_y)):
        raise ValueError("pure-pursuit output is non-finite")

    # curvature -> inverse of radius #
    return curvature, local_x, local_y

def goal_completion_step(
    phase: str,
    motion_stopped: bool,
    yaw_aligned: bool,
    yaw_realign_required: bool,
    rotate_to_goal: bool,
) -> tuple[str, str]:
    """
    Return (next_phase, action) for final goal completion.

    ``yaw_aligned`` is the STRICT final tolerance and must hold before and
    throughout SETTLING. ``yaw_realign_required`` is the wider hysteresis
    threshold used only to resume alignment EARLY if yaw diverges while still
    braking; it cannot authorize SETTLING or GOAL_REACHED.

    Actions are STOP, ALIGN, or SETTLE. Crucially, an active
    ALIGNING_GOAL_YAW phase does not require stopped angular motion; the
    controller is intentionally rotating during that phase.
    """

    # Start stop if we are near the goal #
    if phase == "APPROACH":
        phase = "STOPPING_AT_GOAL"

    if phase == "STOPPING_AT_GOAL":
        if not motion_stopped:
            return phase, "STOP"

        if rotate_to_goal and not yaw_aligned:
            return "ALIGNING_GOAL_YAW", "ALIGN"

        return "STOPPING_AFTER_ALIGNMENT", "STOP"

    if phase == "ALIGNING_GOAL_YAW":
        if rotate_to_goal and not yaw_aligned:
            return phase, "ALIGN"

        return "STOPPING_AFTER_ALIGNMENT", "STOP"

    if phase == "STOPPING_AFTER_ALIGNMENT":
        if not motion_stopped:
            # A large overshoot can trigger correction without waiting for the
            # full stop. Minor braking noise remains in the stopping phase.
            if rotate_to_goal and yaw_realign_required:
                return "ALIGNING_GOAL_YAW", "ALIGN"
            return phase, "STOP"

        # After stopping, the STRICT yaw tolerance is mandatory.
        if rotate_to_goal and not yaw_aligned:
            return "ALIGNING_GOAL_YAW", "ALIGN"

        return "SETTLING_AT_GOAL", "SETTLE"

    if phase == "SETTLING_AT_GOAL":
        if not motion_stopped:
            return "STOPPING_AFTER_ALIGNMENT", "STOP"

        # Do not continue an old dwell if localization or braking drift moves
        # the yaw outside the final contract; resume alignment and reset dwell.
        if rotate_to_goal and not yaw_aligned:
            return "ALIGNING_GOAL_YAW", "ALIGN"

        return phase, "SETTLE"

    raise ValueError(f"unknown goal-completion phase {phase!r}")
################
# Core helpers #
################

###############
# Dataclasses #
###############
@dataclass(frozen=True)
class PathPoint:
    """
    A planar path pose.
    """

    x: float
    y: float
    yaw: Optional[float] = None

@dataclass(frozen=True)
class PathSample:
    """
    A point interpolated at arc length ``s``.
    """

    x: float
    y: float
    yaw: float
    direction: int # forward/backward
    segment_index: int
    s: float


@dataclass(frozen=True)
class PathProjection:
    """
    The closest projection of a query point onto a path segment.
    """

    x: float
    y: float
    distance: float
    segment_index: int
    fraction: float # Alogn the segment
    s: float


@dataclass(frozen=True)
class DirectionCusp:
    """
    An arc-length boundary at which forward/reverse direction changes.
    """

    s: float
    point_index: int
    direction_before: int
    direction_after: int


class PathGeometry:
    """
    Pre-processed geometric path with arc length and direction metadata.
    """

    def __init__(
        self,
        points: Iterable[PathPoint],
        min_point_spacing: float = 0.01, # Remove duplicate points
        reverse_detection_cosine: float = 0.2,
        forward_only: bool = False,
        initial_robot_yaw: Optional[float] = None,
        allow_reverse: bool = True,
        min_yaw_spacing: float = math.radians(2.0),
    ) -> None:

        if not math.isfinite(min_point_spacing) or min_point_spacing < 0.0:
            raise ValueError("min_point_spacing must be non-negative")
        if not math.isfinite(min_yaw_spacing) or not 0.0 < min_yaw_spacing <= math.pi:
            raise ValueError("min_yaw_spacing must be finite and in (0, pi]")
        if (
            not forward_only
            and not 0.0 <= reverse_detection_cosine < 1.0
        ):
            raise ValueError(
                "reverse_detection_cosine must be in the interval [0, 1)"
            )
        if initial_robot_yaw is not None and not math.isfinite(initial_robot_yaw):
            raise ValueError("initial_robot_yaw must be finite when provided")
        if not isinstance(allow_reverse, bool):
            raise ValueError("allow_reverse must be a bool")

        raw_points = list(points)
        if any(
            not math.isfinite(point.x) or not math.isfinite(point.y)
            for point in raw_points
        ):
            raise ValueError("path contains a non-finite position")
        if any(
            point.yaw is not None and not math.isfinite(point.yaw)
            for point in raw_points
        ):
            raise ValueError("path contains a non-finite yaw")

        missing_yaw_count = sum(point.yaw is None for point in raw_points)
        if missing_yaw_count and not forward_only:
            raise ValueError(
                "path contains a missing orientation; missing path yaws are "
                "supported only when forward_only is true"
            )

        # In explicit forward-only mode, path yaw is optional metadata rather   #
        # than a motion-direction classifier.  Mixed paths are therefore valid: #
        # intermediate poses may omit yaw while the final goal may still carry  #
        # an explicit requested orientation.                                    #
        self._forward_only = bool(forward_only)
        self.points = self._remove_near_duplicates(
            raw_points, min_point_spacing, min_yaw_spacing
        )
        self.points, self._terminal_arrival_yaw = (
            self._coalesce_or_reject_zero_translation(self.points, min_yaw_spacing)
        )
        if len(self.points) < 2:
            raise ValueError("path must contain at least two distinct positions")

        self.cumulative_s = [0.0]
        for first, second in zip(self.points, self.points[1:]):
            segment_length = math.hypot(second.x - first.x, second.y - first.y)
            if segment_length <= 0.0:
                raise ValueError("path contains a zero-length segment")
            self.cumulative_s.append(self.cumulative_s[-1] + segment_length)

        # Diagnostic information is populated only when the first segment's
        # waypoint yaw is too close to perpendicular to classify reliably and
        # current robot yaw is used to resolve the initial motion direction.
        self.initial_direction_resolution: Optional[tuple[int, float, float]] = None

        self.segment_directions = self._infer_segment_directions(
            reverse_detection_cosine,
            initial_robot_yaw=initial_robot_yaw,
            allow_reverse=allow_reverse,
        )
        self.cusps = self._find_direction_cusps()
        self.goal_yaw = self._infer_goal_yaw()

    @staticmethod
    def _poses_are_near_duplicates(
        a: PathPoint, b: PathPoint, xy_tolerance: float, yaw_tolerance: float,
    ) -> bool:
        """Both XY and known yaw must agree; absent A* yaw stays XY-only."""
        if math.hypot(b.x - a.x, b.y - a.y) >= xy_tolerance:
            return False
        if a.yaw is None and b.yaw is None:
            return True
        if a.yaw is None or b.yaw is None:
            return False  # Preserve an explicitly supplied orientation.
        return abs(normalize_angle(b.yaw - a.yaw)) < yaw_tolerance

    @staticmethod
    def _remove_near_duplicates(
        points: Sequence[PathPoint],
        min_point_spacing: float,
        min_yaw_spacing: float = math.radians(2.0),
    ) -> list[PathPoint]:
        if len(points) <= 1:
            return list(points)

        filtered = [points[0]]
        for point in points[1:-1]:
            if not PathGeometry._poses_are_near_duplicates(
                filtered[-1], point, min_point_spacing, min_yaw_spacing
            ):
                filtered.append(point)

        # The final pose (and especially the final requested yaw) is authoritative.
        final = points[-1]
        while filtered and PathGeometry._poses_are_near_duplicates(
            filtered[-1], final, min_point_spacing, min_yaw_spacing
        ):
            filtered.pop()
        filtered.append(final)
        return filtered

    @staticmethod
    def _coalesce_or_reject_zero_translation(
        points: Sequence[PathPoint], min_yaw_spacing: float
    ) -> tuple[list[PathPoint], Optional[float]]:
        """Never silently execute or skip a nonterminal pivot.

        This controller requires strictly positive translation segment lengths
        for arc-length interpolation/projection. A coincident *last* pose with
        a different yaw can be handled by the existing final goal-yaw controller.
        """
        if not points:
            return [], None
        out = [points[0]]
        terminal_arrival_yaw: Optional[float] = None
        eps = 1.0e-9  # Only numerically coincident points, not small real moves.
        for index, point in enumerate(points[1:], start=1):
            prev = out[-1]
            if math.hypot(point.x - prev.x, point.y - prev.y) > eps:
                out.append(point)
                continue
            if index == len(points) - 1:
                # Preserve the final goal yaw, but keep the *arrival* yaw for
                # translation interpolation. The existing terminal state owns
                # the final in-place alignment, not the path follower.
                terminal_arrival_yaw = prev.yaw
                out[-1] = point
                continue
            if prev.yaw is not None and point.yaw is not None:
                if abs(normalize_angle(point.yaw - prev.yaw)) >= min_yaw_spacing:
                    raise ValueError(
                        "unsupported intermediate in-place rotation: "
                        "planner must omit pivot primitives or controller "
                        "must explicitly execute rotations"
                    )
            # No proven pivot; merge exact XY duplicates and retain known yaw.
            if point.yaw is not None:
                out[-1] = point
        return out, terminal_arrival_yaw

    def _infer_segment_directions(
        self,
        threshold: float,
        *,
        initial_robot_yaw: Optional[float],
        allow_reverse: bool,
    ) -> list[int]:
        if self._forward_only:
            return [1] * (len(self.points) - 1)

        directions: list[int] = []
        previous_direction = 1

        for index, (first, second) in enumerate(zip(self.points, self.points[1:])):
            dx = second.x - first.x
            dy = second.y - first.y
            length = self.cumulative_s[index + 1] - self.cumulative_s[index]
            yaw = first.yaw if first.yaw is not None else second.yaw

            if yaw is None:
                direction = previous_direction
            else:
                alignment = (math.cos(yaw) * dx + math.sin(yaw) * dy) / length

                if alignment > threshold:
                    direction = 1
                elif alignment < -threshold:
                    direction = -1
                else:
                    motion_yaw = math.atan2(dy, dx)
                    heading_error = abs(normalize_angle(yaw - motion_yaw))

                    # Special handling for the FIRST segment.  A planner may put
                    # the robot's current physical yaw into pose[0] even when the
                    # geometric path initially leaves roughly sideways.  Around
                    # 90 degrees the cosine classifier is intentionally
                    # ambiguous, so use the current robot yaw to choose the
                    # translation direction requiring the smaller initial turn:
                    #
                    #   forward_error = |wrap(segment_yaw - robot_yaw)|
                    #   reverse_error = |wrap(segment_yaw + pi - robot_yaw)|
                    #
                    # If reverse is disabled, the path remains forward and the
                    # controller's ALIGNING_TO_PATH state performs the required
                    # in-place rotation before translating.
                    if index == 0 and not allow_reverse:
                        # Reverse is not permitted, so the only executable
                        # interpretation is forward.  The runtime
                        # ALIGNING_TO_PATH state will rotate to the segment
                        # heading before commanding translation.
                        direction = 1
                    elif index == 0 and initial_robot_yaw is not None:
                        forward_error = abs(
                            normalize_angle(motion_yaw - initial_robot_yaw)
                        )
                        reverse_error = abs(
                            normalize_angle(
                                motion_yaw + math.pi - initial_robot_yaw
                            )
                        )

                        direction = (
                            -1
                            if reverse_error < forward_error
                            else 1
                        )

                        self.initial_direction_resolution = (
                            direction,
                            forward_error,
                            reverse_error,
                        )
                    else:
                        raise ValueError(
                            "path segment %d has ambiguous motion direction: pose "
                            "heading differs from segment displacement by %.1f deg "
                            "(alignment %.3f is inside the reject band [-%.3f, %.3f]); "
                            "no safe initial robot-yaw resolution is available"
                            % (
                                index,
                                math.degrees(heading_error),
                                alignment,
                                threshold,
                                threshold,
                            )
                        )

            directions.append(direction)
            previous_direction = direction

        return directions

    def _find_direction_cusps(self) -> list[DirectionCusp]:
        cusps: list[DirectionCusp] = []
        for segment_index in range(1, len(self.segment_directions)):
            before = self.segment_directions[segment_index - 1]
            after = self.segment_directions[segment_index]

            # Direction change #
            if before != after:
                cusps.append(
                    DirectionCusp(
                        s=self.cumulative_s[segment_index],
                        point_index=segment_index,
                        direction_before=before,
                        direction_after=after,
                    )
                )

        return cusps

    def _infer_goal_yaw(self) -> float:
        final_yaw = self.points[-1].yaw
        if final_yaw is not None:
            return normalize_angle(final_yaw)

        first = self.points[-2]
        second = self.points[-1]
        motion_yaw = math.atan2(second.y - first.y, second.x - first.x)
        if self.segment_directions[-1] < 0:
            motion_yaw += math.pi
        return normalize_angle(motion_yaw)

    @property
    def length(self) -> float:
        return self.cumulative_s[-1]

    @property
    def has_reverse(self) -> bool:
        return any(direction < 0 for direction in self.segment_directions)

    def direction_at(self, s: float) -> int:
        index = bisect_right(self.cumulative_s, clamp(s, 0.0, self.length)) - 1
        index = min(max(index, 0), len(self.segment_directions) - 1)

        return self.segment_directions[index]

    def sample(self, s: float) -> PathSample:
        bounded_s = clamp(s, 0.0, self.length)

        segment_index = bisect_right(self.cumulative_s, bounded_s) - 1
        segment_index = min(max(segment_index, 0), len(self.segment_directions) - 1)

        segment_start_s = self.cumulative_s[segment_index]
        segment_end_s = self.cumulative_s[segment_index + 1]

        fraction = (bounded_s - segment_start_s) / (segment_end_s - segment_start_s)

        first = self.points[segment_index]
        second = self.points[segment_index + 1]
        second_yaw = (
            self._terminal_arrival_yaw
            if segment_index == len(self.segment_directions) - 1
            and self._terminal_arrival_yaw is not None
            else second.yaw
        )

        # Interpolate #
        x = first.x + fraction * (second.x - first.x)
        y = first.y + fraction * (second.y - first.y)

        # No yaw -> segment tangent #
        if self._forward_only and (first.yaw is None or second_yaw is None):
            yaw = math.atan2(second.y - first.y, second.x - first.x)

        elif first.yaw is not None and second_yaw is not None:
            yaw = interpolate_angle(first.yaw, second_yaw, fraction)
        elif first.yaw is not None:
            yaw = first.yaw
        elif second_yaw is not None:
            yaw = second_yaw
        else:
            yaw = math.atan2(second.y - first.y, second.x - first.x)
            if self.segment_directions[segment_index] < 0:
                yaw += math.pi

        return PathSample(
            x=x,
            y=y,
            yaw=normalize_angle(yaw),
            direction=self.segment_directions[segment_index],
            segment_index=segment_index,
            s=bounded_s,
        )

    def next_cusp(self, s: float, current_direction: int) -> Optional[DirectionCusp]:

        for cusp in self.cusps:
            if (cusp.s >= s - 1.0e-9 and cusp.direction_before == current_direction):
                return cusp

        return None

    def project(
        self,
        x: float,
        y: float,
        min_s: Optional[float] = None,
        max_s: Optional[float] = None,
    ) -> Optional[PathProjection]:

        """
        Project onto every path segment overlapping a hard arc-length gate.
        """
        projection_inputs = (
            ("x", x),
            ("y", y),
            ("min_s", min_s),
            ("max_s", max_s),
        )
        for name, value in projection_inputs:
            if value is not None and not math.isfinite(value):
                raise ValueError(f"{name} must be finite")

        requested_min_s = 0.0 if min_s is None else min_s
        requested_max_s = self.length if max_s is None else max_s

        if (requested_min_s > requested_max_s
            or requested_max_s < 0.0
            or requested_min_s > self.length
        ):
            return None

        bounded_min_s = clamp(requested_min_s, 0.0, self.length)
        bounded_max_s = clamp(requested_max_s, 0.0, self.length)

        segment_count = len(self.segment_directions)

        # Crop path to the min, max requested #
        first_index = max(0, bisect_left(self.cumulative_s, bounded_min_s) - 1)
        end_index = min(segment_count, bisect_right(self.cumulative_s, bounded_max_s))

        best: Optional[PathProjection] = None
        for index in range(first_index, end_index):
            first = self.points[index]
            second = self.points[index + 1]

            segment_start_s = self.cumulative_s[index]
            segment_end_s = self.cumulative_s[index + 1]

            # Segments with no overlap with the permitted progress interval #
            # cannot yield an admissible projection.                        #
            overlap_start_s = max(segment_start_s, bounded_min_s)
            overlap_end_s = min(segment_end_s, bounded_max_s)
            if overlap_start_s > overlap_end_s + 1.0e-12:
                continue

            # Project onto the admissible PART of this segment, not onto the
            # complete segment first. If the unrestricted closest point lies
            # outside [min_s, max_s], the nearest admissible point is the
            # corresponding arc-length boundary.
            dx = second.x - first.x
            dy = second.y - first.y
            length_squared = dx * dx + dy * dy
            segment_length = segment_end_s - segment_start_s

            minimum_fraction = (
                (overlap_start_s - segment_start_s) / segment_length
            )
            maximum_fraction = (
                (overlap_end_s - segment_start_s) / segment_length
            )

            unrestricted_fraction = (
                ((x - first.x) * dx + (y - first.y) * dy)
                / length_squared
            )

            fraction = clamp(
                unrestricted_fraction,
                minimum_fraction,
                maximum_fraction,
            )
            projection_s = segment_start_s + fraction * segment_length

            # Actual admissible point #
            projected_x = first.x + fraction * dx
            projected_y = first.y + fraction * dy
            distance = math.hypot(x - projected_x, y - projected_y)
            candidate = PathProjection(
                x=projected_x,
                y=projected_y,
                distance=distance,
                segment_index=index,
                fraction=fraction,
                s=projection_s,
            )
            if best is None or distance < best.distance - 1.0e-12:
                best = candidate

        return best
