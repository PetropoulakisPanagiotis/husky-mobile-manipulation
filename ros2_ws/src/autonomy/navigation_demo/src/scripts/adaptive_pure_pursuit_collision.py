#!/usr/bin/env python3
"""ROS-free conservative grid/rectangular-footprint rotation sweep checks.

Matches the GlobalPlanManager's axis-aligned base_footprint rectangle, with
half-grid-cell diagonal padding so checking cell centers is conservative.
No unknown/out-of-bounds/invalid grid is ever reported as CLEAR.
"""
from __future__ import annotations
from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class GridSnapshot:
    frame: str
    stamp_ns: int
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    data: Sequence[int]


@dataclass(frozen=True)
class FootprintRectangle:
    front: float
    rear: float
    half_width: float

    def validate(self) -> None:
        if any(not math.isfinite(v) or v <= 0 for v in
               (self.front, self.rear, self.half_width)):
            raise ValueError("footprint front/rear/half_width must be finite and > 0")


def rotation_sweep_clear(
    grid: GridSnapshot,
    footprint: FootprintRectangle,
    robot_x: float,
    robot_y: float,
    start_yaw: float,
    end_yaw: float,
    *,
    occupancy_threshold: int = 50,
    unknown_is_obstacle: bool = True,
    max_rotation_step: float = 0.05,
) -> bool:
    """Conservative cell/rectangle intersection across the shortest yaw sweep.

    All inputs and the entire footprint must be contained by the grid. The
    half-cell diagonal expansion conservatively detects intersecting cells.
    Angle discretization is additionally constrained by cell resolution and
    footprint circumscribed radius to bound corner motion between samples.
    """
    footprint.validate()
    vals = (grid.resolution, grid.origin_x, grid.origin_y, grid.origin_yaw,
            robot_x, robot_y, start_yaw, end_yaw, max_rotation_step)
    if (not all(math.isfinite(v) for v in vals) or grid.resolution <= 0 or
            grid.width <= 0 or grid.height <= 0 or
            len(grid.data) != grid.width * grid.height or
            max_rotation_step <= 0 or not 1 <= occupancy_threshold <= 100):
        return False

    co, so = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
    gx = co * (robot_x - grid.origin_x) + so * (robot_y - grid.origin_y)
    gy = -so * (robot_x - grid.origin_x) + co * (robot_y - grid.origin_y)
    delta = (end_yaw - start_yaw + math.pi) % (2 * math.pi) - math.pi
    radius = max(math.hypot(footprint.front, footprint.half_width),
                 math.hypot(footprint.rear, footprint.half_width))
    # Bound a footprint corner's travel between checks to < 1/4 grid cell.
    angular_step = min(max_rotation_step, grid.resolution / (4.0 * radius))
    samples = max(1, math.ceil(abs(delta) / angular_step))
    half_cell_diagonal = grid.resolution / math.sqrt(2)
    front = footprint.front + half_cell_diagonal
    rear = footprint.rear + half_cell_diagonal
    side = footprint.half_width + half_cell_diagonal
    size_x = grid.width * grid.resolution
    size_y = grid.height * grid.resolution
    for k in range(samples + 1):
        theta = start_yaw + delta * k / samples - grid.origin_yaw
        c, s = math.cos(theta), math.sin(theta)
        corners = [(fx, fy) for fx in (-footprint.rear, footprint.front)
                   for fy in (-footprint.half_width, footprint.half_width)]
        transformed = [(gx + c * fx - s * fy, gy + s * fx + c * fy)
                       for fx, fy in corners]
        # Out of grid is unknown, not safe. Check full physical footprint.
        if any(x < 0 or x >= size_x or y < 0 or y >= size_y
               for x, y in transformed):
            return False
        min_x = min(p[0] for p in transformed) - half_cell_diagonal
        max_x = max(p[0] for p in transformed) + half_cell_diagonal
        min_y = min(p[1] for p in transformed) - half_cell_diagonal
        max_y = max(p[1] for p in transformed) + half_cell_diagonal
        x0 = max(0, int(math.floor(min_x / grid.resolution)))
        x1 = min(grid.width - 1, int(math.ceil(max_x / grid.resolution)))
        y0 = max(0, int(math.floor(min_y / grid.resolution)))
        y1 = min(grid.height - 1, int(math.ceil(max_y / grid.resolution)))
        for iy in range(y0, y1 + 1):
            cy = (iy + .5) * grid.resolution - gy
            for ix in range(x0, x1 + 1):
                cx = (ix + .5) * grid.resolution - gx
                lx = c * cx + s * cy
                ly = -s * cx + c * cy
                if -rear <= lx <= front and abs(ly) <= side:
                    occ = grid.data[iy * grid.width + ix]
                    if (occ < 0 and unknown_is_obstacle) or occ >= occupancy_threshold:
                        return False
    return True
