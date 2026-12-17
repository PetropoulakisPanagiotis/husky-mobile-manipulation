"""Static robot envelope derived from hsky_robot_envelope/config/robot_envelope.yaml.

The loader has no ROS node/runtime dependencies except ament_index for resolving
its default installed YAML. Every consumer gets ordinary launch-time parameters.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Optional

import yaml


@dataclass(frozen=True)
class Bounds3D:
    xmin: float
    xmax: float
    ymin: float
    ymax: float
    zmin: float
    zmax: float

    def as_dict(self) -> dict[str, float]:
        return {name: getattr(self, name) for name in (
            "xmin", "xmax", "ymin", "ymax", "zmin", "zmax")}


@dataclass(frozen=True)
class FootprintRectangle:
    front: float
    rear: float
    half_width: float


@dataclass(frozen=True)
class RobotEnvelope:
    frame_id: str
    physical: Bounds3D
    margins: dict[str, dict[str, float]]
    visualization: dict[str, object] = field(default_factory=dict)

    @property
    def planning_footprint_topic(self) -> str:
        topic = self.visualization.get("planning_footprint_topic", "robot_envelope/footprint_planning")
        if not isinstance(topic, str) or not topic.strip():
            raise ValueError("robot_envelope.visualization.planning_footprint_topic must be a nonempty string")
        return topic

    def bounds_3d(self, profile: Optional[str] = None) -> Bounds3D:
        margin = {"x": 0.0, "y": 0.0, "z": 0.0} if profile is None else self._margin(profile)
        b = self.physical
        return Bounds3D(
            b.xmin - margin["x"], b.xmax + margin["x"],
            b.ymin - margin["y"], b.ymax + margin["y"],
            b.zmin, b.zmax + margin["z"],
        )

    def bounds_2d(self, profile: Optional[str] = None) -> dict[str, float]:
        b = self.bounds_3d(profile)
        return {name: getattr(b, name) for name in ("xmin", "xmax", "ymin", "ymax")}

    def filter_parameters(self, profile: Optional[str] = "self_filter") -> dict[str, float]:
        b = self.bounds_3d(profile)
        return {"min_x": b.xmin, "max_x": b.xmax,
                "min_y": b.ymin, "max_y": b.ymax,
                "min_z": b.zmin, "max_z": b.zmax}

    def footprint_2d(self, profile: Optional[str] = "planning") -> list[tuple[float, float]]:
        b = self.bounds_3d(profile)
        # Preserve original Simple A* vertex winding.
        return [(b.xmax, b.ymin), (b.xmax, b.ymax),
                (b.xmin, b.ymax), (b.xmin, b.ymin)]

    def footprint_rectangle(self, profile: Optional[str] = "planning") -> FootprintRectangle:
        b = self.bounds_3d(profile)
        if abs(b.ymin + b.ymax) > 1e-9 or b.xmax <= 0 or b.xmin >= 0:
            raise ValueError("Navigation rectangle requires symmetric Y limits and base frame inside X")
        return FootprintRectangle(front=b.xmax, rear=-b.xmin, half_width=b.ymax)

    def stop_zone_points(self) -> list[float]:
        b = self.bounds_3d("planning")
        return [b.xmax, b.ymax, b.xmax, b.ymin,
                b.xmin, b.ymin, b.xmin, b.ymax]

    def _margin(self, name: str) -> dict[str, float]:
        try:
            return self.margins[name]
        except KeyError as exc:
            raise ValueError(f"Unknown robot envelope profile {name!r}") from exc


def load_envelope(path: Optional[str | Path] = None) -> RobotEnvelope:
    """Read and strictly validate envelope; defaults to installed package share."""
    if path is None:
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory("hsky_robot_envelope")) / "config" / "robot_envelope.yaml"
    path = Path(path).expanduser()
    with path.open("r", encoding="utf-8") as stream:
        raw = yaml.safe_load(stream)
    if not isinstance(raw, dict) or not isinstance(raw.get("robot_envelope"), dict):
        raise ValueError(f"Missing robot_envelope mapping in {path}")
    data = raw["robot_envelope"]
    frame = data.get("frame_id")
    if not isinstance(frame, str) or not frame.strip() or frame.startswith("/"):
        raise ValueError("robot_envelope.frame_id must be a non-empty relative frame")
    b = data.get("bounds")
    if not isinstance(b, dict):
        raise ValueError("robot_envelope.bounds must be a mapping")

    def finite_float(v: object, label: str) -> float:
        if isinstance(v, bool):
            raise ValueError(f"{label} must be a finite number")
        try:
            f = float(v)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{label} must be a finite number") from exc
        if not math.isfinite(f):
            raise ValueError(f"{label} must be finite")
        return f

    physical = Bounds3D(*(finite_float(b.get(k), f"bounds.{k}") for k in (
        "xmin", "xmax", "ymin", "ymax", "zmin", "zmax")))
    if not (physical.xmin < physical.xmax and physical.ymin < physical.ymax
            and physical.zmin < physical.zmax):
        raise ValueError("Robot bounds must satisfy min < max on all axes")
    raw_margins = data.get("margins")
    if not isinstance(raw_margins, dict):
        raise ValueError("robot_envelope.margins must be a mapping")
    margins: dict[str, dict[str, float]] = {}
    for profile in ("self_filter", "planning"):
        raw_margin = raw_margins.get(profile)
        if not isinstance(raw_margin, dict):
            raise ValueError(f"Missing margins.{profile} mapping")
        if profile == "self_filter":
            required = ("x", "y", "z")
        else:
            required = ("x", "y")
        parsed = {k: finite_float(raw_margin.get(k), f"margins.{profile}.{k}")
                  for k in required}
        if parsed["x"] < 0.0 or parsed["y"] < 0.0:
            raise ValueError(f"margins.{profile}.x and .y must be nonnegative")
        parsed.setdefault("z", 0.0)
        margins[profile] = parsed
    visualization = data.get("visualization", {})
    if not isinstance(visualization, dict):
        raise ValueError("robot_envelope.visualization must be a mapping")
    envelope = RobotEnvelope(frame.strip(), physical, margins, visualization)
    hokuyo = envelope.bounds_3d("self_filter")
    if not math.isfinite(hokuyo.zmax) or hokuyo.zmax <= hokuyo.zmin:
        raise ValueError("margins.self_filter.z must give a finite box top above bounds.zmin")
    envelope.footprint_rectangle("planning")  # reject envelope that cannot fit current rectangular consumers
    return envelope
