"""Regression suite for the non-Nav2 reverse-aware nonlinear pose tracker."""
import math
from dataclasses import replace
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from adaptive_pure_pursuit_core import AdaptivePurePursuitCore, PursuitConfig, CoreStepInput
from adaptive_pure_pursuit_geometry import PathPoint, PathGeometry, normalize_angle
from nonlinear_pose_tracker_core import NonlinearPoseTrackingConfig, NonlinearPoseTrackingCore


def config(**kwargs):
    return replace(NonlinearPoseTrackingConfig(
        forward_only=False, allow_reverse=True,
        enable_auto_heading_alignment=False, max_path_heading_error=math.pi,
    ), **kwargs)


def data(x=0., y=0., yaw=0., speed=0., angular=0., t=1.):
    return CoreStepInput(x, y, yaw, speed, 0., angular, True,
                         int(t*1e9), 1/30, t)


def path(points, **kw):
    return PathGeometry([PathPoint(*p) for p in points],
                        forward_only=False, allow_reverse=True, **kw)


def make_tracker(points, **kwargs):
    core=NonlinearPoseTrackingCore(config(**kwargs))
    core.install_path(path(points), 'map', True, 1)
    return core


def test_feedback_is_coordinated_and_uses_physical_yaw():
    c=make_tracker([(0,0,0),(1,0,0),(2,0,0)])
    v,w=c._tracking_velocity_targets(c.path, 0.25, 0,
                                    data(.25,.10,.08), 0.2, 0.0)
    assert v > 0 and w < 0  # left-side robot steers right


def test_reverse_lateral_control_changes_sign_for_same_offset():
    forward=make_tracker([(0,0,0),(1,0,0),(2,0,0)])
    reverse=make_tracker([(0,0,0),(-1,0,0),(-2,0,0)])
    reverse._active_direction = -1  # direct isolated feedback-law test; bypass cusp handover
    v_f,w_f=forward._tracking_velocity_targets(forward.path,.25,0,data(.25,.1,0),.1,0)
    v_r,w_r=reverse._tracking_velocity_targets(reverse.path,.25,0,data(-.25,.1,0),.1,0)
    assert v_f>0 and v_r<0
    assert w_f<0 and w_r>0


def test_reverse_curved_yaw_feedforward_correct_sign():
    forward=make_tracker([(0,0,0),(1,.1,.2),(2,.4,.5)])
    reverse=make_tracker([(0,0,0),(-1,-.1,.2),(-2,-.4,.5)])
    reverse._active_direction = -1
    for core,x,y in [(forward,.5,.05),(reverse,-.5,-.05)]:
        ref=core.path.sample(core.path.cumulative_s[1]/2)
        v,w=core._tracking_velocity_targets(core.path,ref.s,0,
                                            data(ref.x,ref.y,ref.yaw),.1,0)
        assert w>0  # physical body yaw increases in BOTH cases
    assert v>0 or v<0


def test_no_unplanned_in_place_rotation_from_yaw_feedback():
    c=make_tracker([(0,0,0),(1,0,0),(2,0,0)])
    v,w=c._tracking_velocity_targets(c.path,.3,0,data(.3,0,.45),0.,0)
    assert v==w==0.
    c._nonlinear_tracking_this_step=True
    command=c._bounded_command(0, 0.25, .1)
    assert command.angular==0.


def test_moving_turn_radius_applies_to_actual_limited_speed():
    c=make_tracker([(0,0,0),(1,0,0),(2,0,0)])
    c._nonlinear_tracking_this_step=True
    for _ in range(30):
        command=c._bounded_command(.1,.3,1/30)
        assert abs(command.angular) <= abs(command.linear)/.45 + 1e-12
        assert abs(command.angular) <= c.config.max_angular_velocity


def test_no_yaw_fallback_is_pure_pursuit_when_forward_only():
    cfg=replace(config(), forward_only=True, allow_reverse=False)
    c=NonlinearPoseTrackingCore(cfg)
    geometry=PathGeometry([PathPoint(0,0),PathPoint(2,0)],forward_only=True,
                           allow_reverse=False)
    c.install_path(geometry,'map',True,1)
    v,w=c._tracking_velocity_targets(geometry,.2,0,data(.2,.1,.0),.15,-.8)
    assert v == .15 and math.isclose(w, -.12)
    assert not c._nonlinear_tracking_this_step


def test_can_reject_yawless_path_in_strict_mode():
    cfg=replace(config(), forward_only=True, allow_reverse=False,
                nonlinear_fallback_to_pure_pursuit_without_yaw=False)
    c=NonlinearPoseTrackingCore(cfg)
    g=PathGeometry([PathPoint(0,0),PathPoint(2,0)],forward_only=True,
                    allow_reverse=False)
    with pytest.raises(ValueError, match='explicit path yaw'):
        c._tracking_curvature_for_speed(g,0,.3)


def test_angular_velocity_never_exceeds_existing_hard_limit():
    c=make_tracker([(0,0,0),(1,0,0),(2,0,0)],nonlinear_heading_damping=8.0)
    for k in range(8):
        t=c.step(data(.10,.03,.9,t=1.0+k/30))
        assert t.command is not None
        assert abs(t.command.angular)<=c.config.max_angular_velocity+1e-9
        if t.state.startswith('TRACKING'):
            assert abs(t.command.angular)<=abs(t.command.linear)/.45+1e-9


def test_shared_cusp_stop_state_machine_is_reused():
    core=make_tracker([(0,0,0),(1,0,0),(2,0,0),(1,0,0),(0,0,0)])
    assert core.path.has_reverse
    transition=core.step(data(x=.1,t=1.0))
    assert transition.state in ('TRACKING_FORWARD','HEADING_ERROR_REPLAN_REQUIRED')
    assert transition.command.linear>=0
    # The existing core, not nonlinear feedback, must own cusp confirmation.
    t=core._handle_cusp_if_reached(core.path.cusps[0],data(x=2.,t=2.))
    assert t is not None
    assert t.command.linear==0


def test_terminal_goal_rotation_still_requires_grid_authorization():
    core=make_tracker([(0,0,0),(1,0,0),(2,0,0)])
    goal=core._handle_goal(data(x=2.,yaw=.3,t=1.),goal_yaw=0.)
    assert goal.state in {'WAITING_FOR_GOAL_ROTATION_SAFETY','STOPPING_AT_GOAL'}
    assert goal.command.linear==0 and goal.command.angular==0


def test_configuration_rejects_invalid_gains():
    for kwargs in ({'nonlinear_heading_damping':float('nan')},
                   {'nonlinear_lateral_gain':0.0},
                   {'nonlinear_min_moving_turn_radius':-1.0}):
        with pytest.raises(ValueError):
            config(**kwargs).validate()


def test_old_pure_pursuit_tracking_remains_unchanged():
    p=path([(0,0,0),(1,0,0),(2,0,0)])
    c=AdaptivePurePursuitCore(PursuitConfig(forward_only=False,allow_reverse=True,
                                           enable_auto_heading_alignment=False))
    v,w=c._tracking_velocity_targets(p,.2,0,data(),.10,2.0)
    assert v==.10 and math.isclose(w,.20)
    assert c._tracking_curvature_for_speed(p,0,2.0)==2.0


def _ideal_unicycle_run(core, start, cycles=420):
    """Exercise the full supervisory state machine, not just the feedback hook."""
    x, y, yaw = start
    v = w = 0.0
    directions = set()
    states = set()
    for cycle in range(cycles):
        t = 1.0 + cycle / 30.0
        result = core.step(data(x,y,yaw,speed=v,angular=w,t=t))
        states.add(result.state)
        assert result.command is not None
        v,w = result.command.linear, result.command.angular
        assert math.isfinite(v) and math.isfinite(w)
        assert -core.config.max_reverse_velocity-1e-9 <= v <= core.config.max_forward_velocity+1e-9
        assert abs(w) <= core.config.max_angular_velocity+1e-9
        if result.state.startswith('TRACKING'):
            if v > 0.001: directions.add(1)
            if v < -0.001: directions.add(-1)
            assert abs(w) <= abs(v)/core.config.nonlinear_min_moving_turn_radius + 1e-9
        yaw_mid=yaw+w/60.0
        x += v*math.cos(yaw_mid)/30.0
        y += v*math.sin(yaw_mid)/30.0
        yaw = normalize_angle(yaw+w/30.0)
    return x,y,yaw,directions,states


@pytest.mark.parametrize('reverse', [False,True])
def test_closed_loop_reduces_lateral_error_in_both_directions(reverse):
    points = ([(0,0,0),(-1,0,0),(-2,0,0),(-3,0,0)] if reverse
              else [(0,0,0),(1,0,0),(2,0,0),(3,0,0)])
    core = make_tracker(points, desired_linear_velocity=.15,
                 max_forward_velocity=.25,max_reverse_velocity=.20)
    x,y,yaw,directions,states = _ideal_unicycle_run(core, (0,.10,0))
    assert abs(y) < .03, (x,y,yaw,states)
    assert (-1 if reverse else 1) in directions
    assert abs(yaw) < .2


def test_closed_loop_tracks_both_sides_of_curved_motion():
    for reverse in (False, True):
        sign=-1 if reverse else 1
        waypoints=[(sign*.9*math.sin(i*1.0/30),
                    sign*.9*(1-math.cos(i*1.0/30)),i*1.0/30)
                   for i in range(31)]
        core=make_tracker(waypoints,desired_linear_velocity=.12,
                   max_forward_velocity=.25,max_reverse_velocity=.20)
        x,y,yaw,directions,states=_ideal_unicycle_run(core,(0,.025,.025),cycles=210)
        assert sign in directions
        assert x*sign>.25
        assert .05<yaw<1.25, (reverse,x,y,yaw,states)


def test_bounded_longitudinal_feedback_releases_reproduced_65_degree_stall():
    core = make_tracker([(0, 0, 0), (1, 0, 0), (2, 0, 0)])
    # Original law: V*cos(65deg) - kx*0.122*sin(65deg) < 0 -> v = 0.
    pose = data(x=.5, y=.122, yaw=math.radians(65))
    v, w = core._tracking_velocity_targets(core.path, .5, 0, pose, .175, 0.)
    heading_speed = .175 * math.cos(math.radians(65))
    assert math.isclose(v, .5 * heading_speed, abs_tol=1e-9)
    assert v > 0.03
    assert w < 0  # still corrects the robot's planned yaw
    core._nonlinear_tracking_this_step = True
    bounded = core._bounded_command(v, w, 1. / 30)
    assert abs(bounded.angular) <= abs(bounded.linear) / .45 + 1e-12


def test_bounded_longitudinal_feedback_prevents_reverse_zero_cancellation():
    core = make_tracker([(0, 0, 0), (-1, 0, 0), (-2, 0, 0)])
    core._active_direction = -1
    # In reverse the physical yaw error is still planner yaw minus body yaw.
    pose = data(x=-.5, y=-.122, yaw=math.radians(-65))
    v, w = core._tracking_velocity_targets(core.path, .5, 0, pose, .175, 0.)
    assert v < -0.03
    assert w > 0  # planner yaw 0 minus robot yaw -65deg -> positive correction


def test_bounded_longitudinal_feedback_cannot_override_zero_speed_envelope():
    core = make_tracker([(0, 0, 0), (1, 0, 0), (2, 0, 0)])
    v, w = core._tracking_velocity_targets(
        core.path, .5, 0, data(.5, .122, math.radians(65)), 0., 0.
    )
    assert v == 0 and w == 0


def test_tracking_stall_latches_stops_confirms_odometry_and_requests_general_replan():
    core = make_tracker([(0, 0, 0), (1, 0, 0), (2, 0, 0), (3, 0, 0)],
                 nonlinear_progress_timeout=2.0,
                 nonlinear_progress_min_distance=.02)
    pose = dict(x=.5, y=.10, yaw=0, speed=0., angular=0.)
    assert core.step(data(**pose, t=1.)).state == 'TRACKING_FORWARD'
    # Healthy TF but stationary robot. The active speed envelope permits motion.
    stall = core.step(data(**pose, t=3.1))
    assert stall.state == 'STOPPING_FOR_TRACKING_STALL'
    assert not stall.request_general_replan
    assert not stall.goal_reached
    # Remain latched even if pose subsequently changes or START is requested.
    core.reset_for_start()
    assert core.step(data(**pose, t=3.2)).state == 'STOPPING_FOR_TRACKING_STALL'
    assert core.step(data(**pose, t=3.3)).state == 'STOPPING_FOR_TRACKING_STALL'
    ready = core.step(data(**pose, t=3.5))
    assert ready.state == 'TRACKING_STALL_REPLAN_REQUIRED'
    assert ready.request_general_replan
    assert ready.command.linear == ready.command.angular == 0
    assert core.step(data(**pose, t=3.6)).request_general_replan
    # A newly accepted plan releases the latch, not elapsed time.
    core.install_path(path([(0, 0, 0), (1, 0, 0), (2, 0, 0), (3, 0, 0)]),
                      'map', True, 1)
    assert core.step(data(**pose, t=4.)).state == 'TRACKING_FORWARD'


def test_progress_watchdog_resets_after_real_path_progress():
    core = make_tracker([(0, 0, 0), (1, 0, 0), (2, 0, 0), (3, 0, 0)],
                 nonlinear_progress_timeout=3.,
                 nonlinear_progress_min_distance=.02)
    for t, x in [(1., .25), (2.5, .25), (3., .275),
                 (4.5, .275), (5., .30), (6.5, .30)]:
        assert core.step(data(x=x, t=t)).state == 'TRACKING_FORWARD'


def test_progress_watchdog_skips_final_approach_and_yawless_fallback():
    core = make_tracker([(0, 0, 0), (1, 0, 0), (2, 0, 0)])
    for t in (1., 3., 8.):
        assert core.step(data(x=1.75, t=t)).state == 'TRACKING_FORWARD'
    yawless = NonlinearPoseTrackingCore(replace(config(),
        forward_only=True, allow_reverse=False,
        nonlinear_progress_timeout=1.))
    yawless.install_path(PathGeometry([PathPoint(0, 0), PathPoint(3, 0)],
                                       forward_only=True, allow_reverse=False),
                         'map', True, 1)
    for t in (1., 2., 10.):
        assert yawless.step(data(x=.5, t=t)).state == 'TRACKING_FORWARD'


def test_progress_watchdog_config_validation():
    for invalid in (
        {'nonlinear_negative_longitudinal_limit_fraction': 1.},
        {'nonlinear_negative_longitudinal_limit_fraction': -.1},
        {'nonlinear_progress_timeout': 0.},
        {'nonlinear_progress_min_distance': float('nan')},
        {'nonlinear_progress_min_reference_speed': 0.},
        {'nonlinear_progress_watchdog_enabled': 1},
    ):
        with pytest.raises(ValueError):
            config(**invalid).validate()
