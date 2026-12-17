#!/usr/bin/env python3
"""ROS-independent helpers for the post-Collision-Monitor Husky limiter."""

from __future__ import annotations

import math
from typing import Sequence


TwistComponents = tuple[float, float, float, float, float, float]
_ZERO_TWIST: TwistComponents = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
_HUSKY_UNUSED_COMPONENTS = (1, 2, 3, 4)


def validate_watchdog_timing(
    input_timeout: float,
    watchdog_frequency: float,
    *,
    minimum_checks_per_timeout: int = 4,
) -> None:
    """Reject watchdog timing that can make stale-input detection too sluggish."""

    values = (input_timeout, watchdog_frequency)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("watchdog timing values must be finite")
    if input_timeout <= 0.0:
        raise ValueError("input_timeout must be greater than zero")
    if watchdog_frequency <= 0.0:
        raise ValueError("watchdog_frequency must be greater than zero")
    if (
        isinstance(minimum_checks_per_timeout, bool)
        or not isinstance(minimum_checks_per_timeout, int)
    ):
        raise ValueError("minimum_checks_per_timeout must be an integer")
    if minimum_checks_per_timeout < 1:
        raise ValueError("minimum_checks_per_timeout must be at least one")

    watchdog_period = 1.0 / watchdog_frequency
    maximum_period = input_timeout / float(minimum_checks_per_timeout)
    if watchdog_period > maximum_period:
        minimum_frequency = minimum_checks_per_timeout / input_timeout
        raise ValueError(
            "watchdog_frequency is too low for input_timeout: "
            f"period={watchdog_period:.6f} s must be <= "
            f"input_timeout/{minimum_checks_per_timeout}="
            f"{maximum_period:.6f} s; require watchdog_frequency >= "
            f"{minimum_frequency:.3f} Hz"
        )


def _validate_twist(components: Sequence[float], name: str) -> TwistComponents:
    if len(components) != 6:
        raise ValueError(f"{name} must contain exactly six Twist components")
    values = tuple(float(value) for value in components)
    if not all(math.isfinite(value) for value in values):
        raise ValueError(f"{name} must contain only finite values")
    return values  # type: ignore[return-value]


def twist_is_near_zero(
    components: Sequence[float], *, zero_epsilon: float = 1.0e-9
) -> bool:
    """Return True when every Twist component is effectively zero."""

    values = _validate_twist(components, "components")
    if not math.isfinite(zero_epsilon) or zero_epsilon < 0.0:
        raise ValueError("zero_epsilon must be finite and non-negative")
    return all(abs(value) <= zero_epsilon for value in values)


def _has_nonzero_sign_reversal(
    previous_value: float,
    requested_value: float,
    zero_epsilon: float,
) -> bool:
    return (
        abs(previous_value) > zero_epsilon
        and abs(requested_value) > zero_epsilon
        and math.copysign(1.0, previous_value)
        != math.copysign(1.0, requested_value)
    )


def _limit_magnitude_increase(
    previous_value: float,
    requested_value: float,
    maximum_acceleration: float,
    dt: float,
    zero_epsilon: float,
) -> float:
    """Pass magnitude reductions immediately and bound only later increases."""

    requested_magnitude = abs(requested_value)
    if requested_magnitude <= zero_epsilon:
        return 0.0

    previous_magnitude = abs(previous_value)
    if requested_magnitude <= previous_magnitude + zero_epsilon:
        return requested_value

    maximum_magnitude = previous_magnitude + maximum_acceleration * dt
    limited_magnitude = min(requested_magnitude, maximum_magnitude)
    return math.copysign(limited_magnitude, requested_value)


def _limit_angular_z(
    previous_value: float,
    requested_value: float,
    maximum_acceleration: float,
    dt: float,
    zero_epsilon: float,
) -> float:
    """Limit Husky yaw-rate release while allowing left/right reversals in motion.

    Same-sign magnitude reductions remain immediate because this node is after
    Collision Monitor. Same-sign increases are one-sided acceleration limited.
    A genuine sign reversal is different: it is moved toward the new signed
    value at the configured angular-acceleration rate instead of stopping the
    complete robot.

    During a reversal, an immediate reduction in requested magnitude is still
    honored. This keeps the downstream output magnitude no larger than the
    Collision Monitor request while the sign crosses zero over subsequent
    samples.
    """

    if abs(requested_value) <= zero_epsilon:
        return 0.0

    if not _has_nonzero_sign_reversal(
        previous_value, requested_value, zero_epsilon
    ):
        return _limit_magnitude_increase(
            previous_value,
            requested_value,
            maximum_acceleration,
            dt,
            zero_epsilon,
        )

    maximum_delta = maximum_acceleration * dt
    delta = requested_value - previous_value
    limited_delta = min(max(delta, -maximum_delta), maximum_delta)
    output = previous_value + limited_delta

    # A downstream safety filter must never retain a larger yaw-rate magnitude
    # than the current Collision Monitor-approved request merely to satisfy a
    # smooth sign handoff. Reductions take precedence over comfort/rate limits.
    requested_magnitude = abs(requested_value)
    if abs(output) > requested_magnitude:
        output = math.copysign(requested_magnitude, output)

    if abs(output) <= zero_epsilon:
        return 0.0
    return output


def _enforce_lateral_acceleration_limit(
    linear_x: float,
    angular_z: float,
    maximum_lateral_acceleration: float,
) -> tuple[float, float]:
    """Enforce ``|v * omega| <= a_lat,max`` while preserving yaw authority."""

    absolute_angular_velocity = abs(angular_z)
    if absolute_angular_velocity == 0.0:
        return linear_x, angular_z

    maximum_linear_velocity = (
        maximum_lateral_acceleration / absolute_angular_velocity
    )
    if abs(linear_x) <= maximum_linear_velocity:
        return linear_x, angular_z

    return math.copysign(maximum_linear_velocity, linear_x), angular_z


def _validate_husky_planar_components(
    values: TwistComponents,
    name: str,
    zero_epsilon: float,
) -> None:
    for index in _HUSKY_UNUSED_COMPONENTS:
        if abs(values[index]) > zero_epsilon:
            component_names = (
                "linear.x",
                "linear.y",
                "linear.z",
                "angular.x",
                "angular.y",
                "angular.z",
            )
            raise ValueError(
                f"{name}.{component_names[index]} must be zero for this Husky "
                "planar limiter"
            )


def limit_twist_one_sided(
    previous_final: Sequence[float],
    requested: Sequence[float],
    max_linear_acceleration: float,
    max_angular_acceleration: float,
    dt: float,
    *,
    max_lateral_acceleration: float = math.inf,
    zero_epsilon: float = 1.0e-9,
) -> tuple[TwistComponents, bool]:
    """Limit a post-Collision-Monitor command for a skid-steer Husky.

    ``previous_final`` is the Twist actually published on the previous sample;
    ``requested`` is the newest Collision Monitor-approved Twist.

    The policy is deliberately asymmetric for the Husky's two commanded DOFs:

    * an all-zero request is an immediate safety STOP;
    * ``linear.x`` forward/reverse reversal brakes the complete robot to zero
      before motion is allowed in the opposite longitudinal direction;
    * same-direction ``linear.x`` magnitude reductions are immediate, while
      magnitude increases are acceleration-limited from the actual final output;
    * ``angular.z`` left/right reversal does **not** stop ``linear.x``. Yaw rate
      moves through zero under the angular-acceleration limit;
    * same-direction ``angular.z`` reductions remain immediate, and increases
      are one-sided acceleration-limited;
    * the final pair is constrained by ``|linear.x * angular.z|`` by reducing
      only ``|linear.x|`` so steering authority is retained.

    The remaining four Twist components are not valid Husky commands and are
    required to be zero. ``max_lateral_acceleration`` defaults to infinity only
    for direct callers that have not requested this additional constraint; the
    ROS node supplies the controller's configured finite limit.

    Returns ``(output, request_reached)``. ``request_reached`` is true only when
    the complete requested planar Twist is published unchanged (within the
    configured zero tolerance).
    """

    previous_values = _validate_twist(previous_final, "previous_final")
    requested_values = _validate_twist(requested, "requested")
    finite_scalars = (
        max_linear_acceleration,
        max_angular_acceleration,
        dt,
        zero_epsilon,
    )
    if not all(math.isfinite(value) for value in finite_scalars):
        raise ValueError("one-sided limiter scalar inputs must all be finite")
    if not (
        math.isfinite(max_lateral_acceleration)
        or max_lateral_acceleration == math.inf
    ):
        raise ValueError(
            "max_lateral_acceleration must be finite or positive infinity"
        )
    if max_linear_acceleration <= 0.0:
        raise ValueError("max_linear_acceleration must be greater than zero")
    if max_angular_acceleration <= 0.0:
        raise ValueError("max_angular_acceleration must be greater than zero")
    if dt < 0.0:
        raise ValueError("dt must be non-negative")
    if max_lateral_acceleration <= 0.0:
        raise ValueError("max_lateral_acceleration must be greater than zero")
    if zero_epsilon < 0.0:
        raise ValueError("zero_epsilon must be non-negative")

    _validate_husky_planar_components(
        previous_values, "previous_final", zero_epsilon
    )
    _validate_husky_planar_components(requested_values, "requested", zero_epsilon)

    # Safety STOP is an immediate reduction and is therefore never ramped.
    if twist_is_near_zero(requested_values, zero_epsilon=zero_epsilon):
        return _ZERO_TWIST, True

    previous_linear_x = previous_values[0]
    requested_linear_x = requested_values[0]
    previous_angular_z = previous_values[5]
    requested_angular_z = requested_values[5]

    # Longitudinal forward/reverse handoff is intentionally stricter than a yaw
    # direction change. Brake the complete robot before changing drive direction.
    if _has_nonzero_sign_reversal(
        previous_linear_x, requested_linear_x, zero_epsilon
    ):
        return _ZERO_TWIST, False

    output_linear_x = _limit_magnitude_increase(
        previous_linear_x,
        requested_linear_x,
        max_linear_acceleration,
        dt,
        zero_epsilon,
    )
    output_angular_z = _limit_angular_z(
        previous_angular_z,
        requested_angular_z,
        max_angular_acceleration,
        dt,
        zero_epsilon,
    )
    output_linear_x, output_angular_z = _enforce_lateral_acceleration_limit(
        output_linear_x,
        output_angular_z,
        max_lateral_acceleration,
    )

    output: TwistComponents = (
        0.0 if abs(output_linear_x) <= zero_epsilon else output_linear_x,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0 if abs(output_angular_z) <= zero_epsilon else output_angular_z,
    )
    request_reached = all(
        abs(output_value - requested_value) <= zero_epsilon
        for output_value, requested_value in zip(output, requested_values)
    )
    return output, request_reached
