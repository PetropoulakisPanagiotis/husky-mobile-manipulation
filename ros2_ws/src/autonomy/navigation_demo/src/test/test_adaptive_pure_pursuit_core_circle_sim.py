#!/usr/bin/env python3
"""Pure-Python Adaptive Pure Pursuit test + fake robot simulator + GUI.

This single file serves two purposes:

1. Automated pytest:
       python3 -m pytest -q test_adaptive_pure_pursuit_core_circle_sim.py

2. Standalone visual simulation:
       python3 test_adaptive_pure_pursuit_core_circle_sim.py

No ROS 2 runtime is required.  The test imports the real ROS-independent
AdaptivePurePursuitCore and feeds its velocity commands into a small ideal
planar robot model.

The simulator is intentionally simple.  It validates controller behavior,
not Husky skid-steer tire slip, motor dynamics, terrain, or payload physics.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import sys
from typing import Optional

import pytest


# Support the usual ROS package layout:
#
#   package/
#     scripts/adaptive_pure_pursuit_core.py
#     scripts/adaptive_pure_pursuit_geometry.py
#     test/test_adaptive_pure_pursuit_core_circle_sim.py
#
# and also allow this file to sit beside the two modules for quick local use.
_THIS_DIR = Path(__file__).resolve().parent
_CANDIDATE_MODULE_DIRS = (
    _THIS_DIR,
    _THIS_DIR / "scripts",
    _THIS_DIR.parent / "scripts",
)
for _module_dir in _CANDIDATE_MODULE_DIRS:
    if (
        (_module_dir / "adaptive_pure_pursuit_core.py").exists()
        and (_module_dir / "adaptive_pure_pursuit_geometry.py").exists()
    ):
        if str(_module_dir) not in sys.path:
            sys.path.insert(0, str(_module_dir))
        break

from adaptive_pure_pursuit_core import (  # noqa: E402
    AdaptivePurePursuitCore,
    PursuitConfig,
    CoreStepInput,
    VelocityCommand,
)
from adaptive_pure_pursuit_geometry import (  # noqa: E402
    PathGeometry,
    PathPoint,
    normalize_angle,
    quaternion_is_unset,
)


@dataclass
class FakeRobot:
    """Very small ideal planar robot used only by this pure-Python test."""

    x: float
    y: float
    yaw: float
    linear_speed: float = 0.0
    angular_speed: float = 0.0

    def apply(self, command: VelocityCommand, dt: float) -> None:
        """Integrate one ideal unicycle step using midpoint heading."""
        if dt <= 0.0 or not math.isfinite(dt):
            raise ValueError("dt must be finite and greater than zero")

        self.linear_speed = command.linear
        self.angular_speed = command.angular

        midpoint_yaw = self.yaw + 0.5 * self.angular_speed * dt
        self.x += self.linear_speed * math.cos(midpoint_yaw) * dt
        self.y += self.linear_speed * math.sin(midpoint_yaw) * dt
        self.yaw = normalize_angle(self.yaw + self.angular_speed * dt)


@dataclass(frozen=True)
class SimulationSample:
    """One controller/robot sample stored for assertions and visualization."""

    time_s: float
    x: float
    y: float
    yaw: float
    linear: float
    angular: float
    state: str
    progress_s: float
    expected_progress_s: float
    path_error: float


@dataclass(frozen=True)
class SimulationResult:
    """Deterministic result returned by the shared test/simulator function."""

    config: PursuitConfig
    path: PathGeometry
    samples: list[SimulationSample]
    visited_states: frozenset[str]
    goal_reached: bool
    final_position_error: float
    final_yaw_error: float
    max_path_error: float


def make_circle_arc_path(
    radius: float = 3.0,
    sweep_radians: float = math.radians(300.0),
    point_count: int = 121,
) -> PathGeometry:
    """Create a forward-only circle arc with only an explicit final yaw."""
    if radius <= 0.0 or not math.isfinite(radius):
        raise ValueError("radius must be finite and greater than zero")
    if not 0.0 < sweep_radians < 2.0 * math.pi:
        raise ValueError("sweep_radians must lie in (0, 2*pi)")
    if point_count < 3:
        raise ValueError("point_count must be at least 3")

    points: list[PathPoint] = []
    for index in range(point_count):
        angle = sweep_radians * index / (point_count - 1)
        # Deliberately omit intermediate path yaws. The final point keeps the
        # requested terminal orientation, matching the forward-only ROS path
        # contract exercised by this test.
        yaw = (
            normalize_angle(angle + math.pi / 2.0)
            if index == point_count - 1
            else None
        )
        points.append(
            PathPoint(
                x=radius * math.cos(angle),
                y=radius * math.sin(angle),
                yaw=yaw,
            )
        )

    return PathGeometry(points, forward_only=True)


def run_closed_loop_simulation(
    dt: float = 1.0 / 30.0,
    max_time_s: float = 90.0,
) -> SimulationResult:
    """Run the same deterministic simulation used by pytest and the GUI."""
    if dt <= 0.0 or not math.isfinite(dt):
        raise ValueError("dt must be finite and greater than zero")
    if max_time_s <= 0.0 or not math.isfinite(max_time_s):
        raise ValueError("max_time_s must be finite and greater than zero")

    config = PursuitConfig()
    core = AdaptivePurePursuitCore(config)
    path = make_circle_arc_path()

    install = core.install_path(path, frame="map", controller_enabled=True, mission_id=1)
    if install.state != "TRACKING":
        raise RuntimeError(
            f"unexpected path-install state {install.state!r}: {install.reason}"
        )

    # Start 10 cm outside the circular path.  The yaw is tangent to the first
    # path point, so this first demo focuses on ordinary tracking rather than
    # deliberately triggering rotate-to-path alignment.
    robot = FakeRobot(
        x=3.10,
        y=0.0,
        yaw=math.pi / 2.0,
    )

    samples: list[SimulationSample] = []
    visited_states: set[str] = set()
    max_path_error = 0.0
    goal_reached = False

    max_steps = int(math.ceil(max_time_s / dt))

    for step_index in range(max_steps):
        now_s = step_index * dt

        transition = core.step(
            CoreStepInput(
                robot_x=robot.x,
                robot_y=robot.y,
                robot_yaw=robot.yaw,
                measured_forward_speed=robot.linear_speed,
                measured_lateral_speed=0.0,
                measured_angular_speed=robot.angular_speed,
                odometry_valid=True,
                odom_sample_ns=int((step_index + 1) * dt * 1.0e9),
                dt=dt,
                now_steady_s=now_s,
            )
        )

        if transition.fault_code is not None:
            raise RuntimeError(
                f"controller fault {transition.fault_code}: {transition.reason}"
            )
        if transition.command is None:
            raise RuntimeError(
                f"controller state {transition.state!r} produced no command"
            )

        visited_states.add(transition.state)

        # Apply the *real core's* command to the fake robot, then feed the
        # resulting speed/pose back to the core on the next iteration.
        robot.apply(transition.command, dt)

        projection = path.project(robot.x, robot.y)
        if projection is None:
            raise RuntimeError("fake robot could no longer be projected onto path")

        path_error = projection.distance
        max_path_error = max(max_path_error, path_error)

        samples.append(
            SimulationSample(
                time_s=now_s,
                x=robot.x,
                y=robot.y,
                yaw=robot.yaw,
                linear=transition.command.linear,
                angular=transition.command.angular,
                state=transition.state,
                progress_s=core.progress_s,
                expected_progress_s=core.expected_progress_s,
                path_error=path_error,
            )
        )

        if transition.goal_reached:
            goal_reached = True
            break

    goal = path.points[-1]
    final_position_error = math.hypot(robot.x - goal.x, robot.y - goal.y)
    final_yaw_error = abs(normalize_angle(path.goal_yaw - robot.yaw))

    return SimulationResult(
        config=config,
        path=path,
        samples=samples,
        visited_states=frozenset(visited_states),
        goal_reached=goal_reached,
        final_position_error=final_position_error,
        final_yaw_error=final_yaw_error,
        max_path_error=max_path_error,
    )


def test_core_tracks_circle_arc_to_verified_goal() -> None:
    """Automated pure-core test using the same simulation shown by the GUI."""
    result = run_closed_loop_simulation()

    assert result.goal_reached, (
        "controller did not reach the goal within the simulation timeout"
    )
    assert "TRACKING_FORWARD" in result.visited_states

    # This is intentionally tighter than the controller's max_path_deviation.
    # It catches major tracking regressions while leaving enough room for the
    # simple fake kinematic model and finite controller update rate.
    assert result.max_path_error < 0.20

    assert (
        result.final_position_error
        <= result.config.goal_position_tolerance
    )
    assert (
        result.final_yaw_error
        <= result.config.goal_yaw_tolerance
    )


def robot_polygon(
    x: float,
    y: float,
    yaw: float,
    length: float = 0.95,
    width: float = 0.67,
) -> list[tuple[float, float]]:
    """Return corners for a simple Husky-sized rectangular robot drawing."""
    half_length = 0.5 * length
    half_width = 0.5 * width

    local_corners = (
        (half_length, half_width),
        (half_length, -half_width),
        (-half_length, -half_width),
        (-half_length, half_width),
    )

    cosine = math.cos(yaw)
    sine = math.sin(yaw)

    return [
        (
            x + cosine * local_x - sine * local_y,
            y + sine * local_x + cosine * local_y,
        )
        for local_x, local_y in local_corners
    ]


def show_animation(
    result: SimulationResult,
    playback_speed: float = 4.0,
) -> None:
    """Display the exact pytest simulation in a small Matplotlib GUI."""
    if playback_speed <= 0.0 or not math.isfinite(playback_speed):
        raise ValueError("playback_speed must be finite and greater than zero")
    if not result.samples:
        raise ValueError("simulation contains no samples")

    # Import Matplotlib only for visual mode.  Plain pytest does not depend on
    # an available display server.
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    from matplotlib.patches import Polygon

    path_x = [point.x for point in result.path.points]
    path_y = [point.y for point in result.path.points]
    trace_x = [sample.x for sample in result.samples]
    trace_y = [sample.y for sample in result.samples]

    figure, axis = plt.subplots(figsize=(8.0, 8.0))

    axis.plot(
        path_x,
        path_y,
        linewidth=2.0,
        label="planned path",
    )
    trace_line, = axis.plot(
        [],
        [],
        linewidth=1.5,
        label="fake robot trajectory",
    )

    first = result.samples[0]
    robot_patch = Polygon(
        robot_polygon(first.x, first.y, first.yaw),
        closed=True,
        alpha=0.35,
    )
    axis.add_patch(robot_patch)

    heading_line, = axis.plot(
        [],
        [],
        linewidth=2.0,
        label="robot heading",
    )

    status_text = axis.text(
        0.02,
        0.98,
        "",
        transform=axis.transAxes,
        verticalalignment="top",
        family="monospace",
    )

    axis.set_aspect("equal", adjustable="box")
    axis.set_xlabel("x [m]")
    axis.set_ylabel("y [m]")
    axis.set_title("Adaptive Pure Pursuit — pure-core circle test")
    axis.grid(True)
    axis.legend(loc="lower left")

    margin = 1.0
    all_x = path_x + trace_x
    all_y = path_y + trace_y
    axis.set_xlim(min(all_x) - margin, max(all_x) + margin)
    axis.set_ylim(min(all_y) - margin, max(all_y) + margin)

    # The simulation is 30 Hz.  Display every second sample to reduce GUI work.
    frame_stride = 2
    frame_indices = list(range(0, len(result.samples), frame_stride))
    if frame_indices[-1] != len(result.samples) - 1:
        frame_indices.append(len(result.samples) - 1)

    interval_ms = (
        (1000.0 / 30.0)
        * frame_stride
        / playback_speed
    )

    def update(frame_number: int):
        sample_index = frame_indices[frame_number]
        sample = result.samples[sample_index]

        trace_line.set_data(
            trace_x[: sample_index + 1],
            trace_y[: sample_index + 1],
        )

        robot_patch.set_xy(
            robot_polygon(sample.x, sample.y, sample.yaw)
        )

        heading_length = 0.70
        heading_line.set_data(
            [
                sample.x,
                sample.x + heading_length * math.cos(sample.yaw),
            ],
            [
                sample.y,
                sample.y + heading_length * math.sin(sample.yaw),
            ],
        )

        status_text.set_text(
            "t = %5.1f s\n"
            "state = %s\n"
            "v = %+0.3f m/s\n"
            "w = %+0.3f rad/s\n"
            "path error = %0.3f m\n"
            "progress = %0.2f m\n"
            "expected = %0.2f m"
            % (
                sample.time_s,
                sample.state,
                sample.linear,
                sample.angular,
                sample.path_error,
                sample.progress_s,
                sample.expected_progress_s,
            )
        )

        return (
            trace_line,
            robot_patch,
            heading_line,
            status_text,
        )

    animation = FuncAnimation(
        figure,
        update,
        frames=len(frame_indices),
        interval=interval_ms,
        blit=False,
        repeat=False,
    )

    # Keep the animation object alive for as long as the GUI window exists.
    figure._adaptive_pp_animation = animation  # type: ignore[attr-defined]

    plt.show()


def print_summary(result: SimulationResult) -> None:
    """Print the same useful values that the automated test checks."""
    final_state = (
        result.samples[-1].state
        if result.samples
        else "NO_SAMPLES"
    )
    simulated_time = (
        result.samples[-1].time_s
        if result.samples
        else 0.0
    )

    print("Adaptive Pure Pursuit pure-core circle simulation")
    print(f"  goal reached:       {result.goal_reached}")
    print(f"  final state:        {final_state}")
    print(f"  simulated time:     {simulated_time:.2f} s")
    print(
        f"  final position err: "
        f"{result.final_position_error:.3f} m"
    )
    print(
        f"  final yaw err:      "
        f"{math.degrees(result.final_yaw_error):.2f} deg"
    )
    print(
        f"  max path error:     "
        f"{result.max_path_error:.3f} m"
    )


def main(argv: Optional[list[str]] = None) -> int:
    """Run this pytest file directly as the visual simulator."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--no-gui",
        action="store_true",
        help="run the exact test simulation without opening Matplotlib",
    )
    parser.add_argument(
        "--playback-speed",
        type=float,
        default=4.0,
        help="GUI playback multiplier (default: 4.0)",
    )
    args = parser.parse_args(argv)

    result = run_closed_loop_simulation()
    print_summary(result)

    # Apply the same basic pass/fail criteria as pytest when run directly.
    passed = (
        result.goal_reached
        and "TRACKING_FORWARD" in result.visited_states
        and result.max_path_error < 0.20
        and result.final_position_error
        <= result.config.goal_position_tolerance
        and result.final_yaw_error
        <= result.config.goal_yaw_tolerance
    )

    if not passed:
        print("  RESULT: FAIL")
        return 1

    print("  RESULT: PASS")

    if not args.no_gui:
        show_animation(
            result,
            playback_speed=args.playback_speed,
        )

    return 0



def test_forward_only_accepts_missing_yaws_and_preserves_final_goal_yaw() -> None:
    """Mixed missing/present yaws are valid in explicit forward-only mode."""
    requested_goal_yaw = math.pi / 2.0
    path = PathGeometry(
        [
            PathPoint(0.0, 0.0, None),
            PathPoint(1.0, 0.0, None),
            PathPoint(2.0, 0.0, requested_goal_yaw),
        ],
        forward_only=True,
    )

    assert path.segment_directions == [1, 1]
    assert path.cusps == []
    assert not path.has_reverse
    assert math.isclose(path.goal_yaw, requested_goal_yaw)

    # A segment whose yaw is missing uses its geometric forward tangent.
    assert math.isclose(path.sample(0.5).yaw, 0.0, abs_tol=1.0e-12)


def test_forward_only_ignores_planner_yaw_for_motion_direction() -> None:
    """Contradictory planner yaw must not manufacture reverse motion."""
    path = PathGeometry(
        [
            PathPoint(0.0, 0.0, math.pi),
            PathPoint(1.0, 0.0, math.pi),
            PathPoint(2.0, 0.0, 0.25),
        ],
        forward_only=True,
    )

    assert path.segment_directions == [1, 1]
    assert path.cusps == []
    assert math.isclose(path.goal_yaw, 0.25)


def test_missing_yaw_remains_invalid_when_forward_only_is_disabled() -> None:
    """Reverse-capable direction inference still requires path orientation."""
    with pytest.raises(ValueError, match="forward_only"):
        PathGeometry(
            [
                PathPoint(0.0, 0.0, None),
                PathPoint(1.0, 0.0, 0.0),
            ],
            forward_only=False,
        )


def test_only_exact_zero_quaternion_is_treated_as_missing() -> None:
    assert quaternion_is_unset(0.0, 0.0, 0.0, 0.0)
    assert not quaternion_is_unset(0.0, 0.0, 0.0, 1.0)
    assert not quaternion_is_unset(1.0e-12, 0.0, 0.0, 0.0)

if __name__ == "__main__":
    raise SystemExit(main())
