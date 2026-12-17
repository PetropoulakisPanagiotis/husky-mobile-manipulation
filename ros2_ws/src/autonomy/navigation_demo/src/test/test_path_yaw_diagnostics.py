"""ROS-free regression tests for diagnostic-only path yaw measurement."""
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))

from adaptive_pure_pursuit_core import AdaptivePurePursuitCore, PursuitConfig, CoreStepInput
from adaptive_pure_pursuit_geometry import PathGeometry, PathPoint, normalize_angle


def sample(core, x=0.0, y=0.0, yaw=0.0, t=1.0):
    return core.step(CoreStepInput(
        robot_x=x, robot_y=y, robot_yaw=yaw,
        measured_forward_speed=0.0, measured_lateral_speed=0.0,
        measured_angular_speed=0.0, odometry_valid=True,
        odom_sample_ns=int(t * 1e9), dt=1/30, now_steady_s=t,
    ))


def make_core(points, *, forward_only=False, allow_reverse=True):
    config = PursuitConfig(
        forward_only=forward_only, allow_reverse=allow_reverse,
        enable_auto_heading_alignment=False,
        max_path_heading_error=math.pi,
    )
    path = PathGeometry(
        points, forward_only=forward_only, allow_reverse=allow_reverse,
    )
    core = AdaptivePurePursuitCore(config)
    core.install_path(path, 'map', True, 1)
    return core, path


def test_signed_yaw_error_wraps_at_pi_boundary():
    # Forward translation toward the west; robot 2 degrees clockwise from
    # desired 179-degree heading across the +pi/-pi discontinuity.
    core, path = make_core([PathPoint(0, 0, math.radians(179)),
                            PathPoint(-2, 0, math.radians(179))])
    step = sample(core, yaw=math.radians(-179))
    assert core.accepted_tracking_error == 0.0
    assert step.state != 'PATH_DEVIATION'
    assert math.isclose(core.accepted_yaw_error, math.radians(-2), abs_tol=1e-9)


def test_error_samples_accepted_projection_not_lookahead():
    # Planned yaw changes along a translated path. Near start the desired yaw
    # is 0 deg, not the final 20 deg yaw or a lookahead pose yaw.
    core, path = make_core([PathPoint(0,0,0),PathPoint(1,0,math.radians(20)),
                            PathPoint(2,0,math.radians(20))])
    sample(core, x=0.25, yaw=0.0)
    assert math.isclose(core.accepted_yaw_error, math.radians(5), abs_tol=1e-9)


def test_reverse_uses_physical_robot_yaw_without_plus_pi():
    core, path = make_core([PathPoint(0,0,0),PathPoint(-2,0,0)])
    # Initial reverse handover stops and confirms odometry before tracking.
    result = None
    for i in range(30):
        result = sample(core, yaw=0.1, t=1.0+i*0.05)
        if core.accepted_yaw_error is not None:
            break
    assert core.accepted_yaw_error is not None, (result.state if result else None)
    assert math.isclose(core.accepted_yaw_error, -0.1, abs_tol=1e-9)


def test_unoriented_astar_path_reports_no_yaw_diagnostic():
    core, path = make_core([PathPoint(0,0),PathPoint(2,0)],
                            forward_only=True, allow_reverse=False)
    sample(core, x=0.1, yaw=0.25)
    assert core.accepted_tracking_error == 0.0
    assert core.accepted_yaw_error is None


def test_goal_yaw_alone_does_not_fake_driving_yaw():
    core, path = make_core([PathPoint(0,0),PathPoint(2,0,math.pi/2)],
                            forward_only=True, allow_reverse=False)
    sample(core, x=0.1, yaw=0.25)
    assert core.accepted_yaw_error is None


def test_resets_when_no_path_or_goal_only():
    core, path = make_core([PathPoint(0,0,0),PathPoint(2,0,0)])
    sample(core, yaw=0.2)
    assert core.accepted_yaw_error is not None
    core.clear_target()
    assert core.accepted_yaw_error is None
    sample(core, yaw=0.2, t=2)
    assert core.accepted_yaw_error is None


def test_resets_on_target_replacement():
    core, path = make_core([PathPoint(0,0,0),PathPoint(2,0,0)])
    sample(core, yaw=0.2)
    assert core.accepted_yaw_error is not None
    new_path = PathGeometry([PathPoint(0,0),PathPoint(2,0)], forward_only=True)
    core.install_path(new_path, 'map', True, 2)
    assert core.accepted_yaw_error is None
