"""ROS-independent timing checks for on-demand camera captures.

A message received after subscribing is not necessarily a newly captured image.
Compare the Image header stamp to the trigger time in the *same ROS clock*.
A failed/unknown check is not accepted as fresh evidence.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class CaptureLimits:
    capture_timeout_seconds: float = 5.0
    max_image_age_seconds: float = 2.0
    max_future_skew_seconds: float = 0.2

    def __post_init__(self) -> None:
        for field_name in (
            "capture_timeout_seconds",
            "max_image_age_seconds",
            "max_future_skew_seconds",
        ):
            value = getattr(self, field_name)
            if not isinstance(value, (int, float)) or not 0 <= value < float("inf"):
                raise ValueError(f"{field_name} must be finite and nonnegative")
        if self.capture_timeout_seconds == 0 or self.max_image_age_seconds == 0:
            raise ValueError("capture timeout and image max age must be > 0")


def validate_image_stamp(
    *,
    stamp_sec: int,
    stamp_nanosec: int,
    trigger_ros_seconds: float,
    now_ros_seconds: float,
    limits: CaptureLimits,
) -> str | None:
    """Return None if stamp is usable, otherwise explain why it is rejected.

    The sensor header and ROS node clock must share one time domain, including
    simulated time when use_sim_time is enabled. Zero/uninitialized stamps and
    frames captured before the request are rejected (even if received after it).
    """
    if stamp_sec < 0 or not (0 <= stamp_nanosec < 1_000_000_000):
        return "invalid Image header stamp"
    stamp = stamp_sec + stamp_nanosec * 1e-9
    if stamp <= 0 or trigger_ros_seconds <= 0 or now_ros_seconds <= 0:
        return "uninitialized Image stamp or ROS clock"
    if stamp < trigger_ros_seconds:
        return "Image was timestamped before the inspection trigger"
    age = now_ros_seconds - stamp
    if age > limits.max_image_age_seconds:
        return f"Image too old: {age:.3f}s"
    if age < -limits.max_future_skew_seconds:
        return f"Image header is ahead of ROS clock by {-age:.3f}s"
    return None
