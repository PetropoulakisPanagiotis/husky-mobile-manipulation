"""Pure-Python regression tests for the new APP alignment safety checker."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from adaptive_pure_pursuit_collision import GridSnapshot, FootprintRectangle, rotation_sweep_clear


def grid(width=120, height=120, resolution=.05, origin_x=-3, origin_y=-3,
         origin_yaw=0., unknown=False):
    return GridSnapshot('map', 100, width, height, resolution,
                        origin_x, origin_y, origin_yaw,
                        [-1 if unknown else 0] * (width * height))


def occupy_at(g, x, y, value=100):
    dx, dy = x-g.origin_x, y-g.origin_y
    c,s = math.cos(g.origin_yaw), math.sin(g.origin_yaw)
    ux,uy = c*dx+s*dy, -s*dx+c*dy
    ix,iy = int(math.floor(ux/g.resolution)), int(math.floor(uy/g.resolution))
    assert 0 <= ix < g.width and 0 <= iy < g.height
    g.data[iy*g.width+ix] = value


def test_empty_rotation_clear():
    g=grid(); f=FootprintRectangle(.55,.66,.405)
    assert rotation_sweep_clear(g,f,0.,0.,0.,math.pi/2)


def test_center_cell_collision():
    g=grid(); f=FootprintRectangle(.55,.66,.405)
    occupy_at(g,0,0)
    assert not rotation_sweep_clear(g,f,0,0,0,math.pi/2)


def test_mid_sweep_collision_while_endpoints_clear():
    # Point at radius .60 and angle 225deg in map frame: inside rectangle
    # halfway through rotation, but outside both the start/end rectangles.
    g=grid(); f=FootprintRectangle(.55,.66,.25)
    occupy_at(g,-.42,-.42)
    assert rotation_sweep_clear(g,f,0,0,0,0)  # initial footprint free
    assert rotation_sweep_clear(g,f,0,0,math.pi/2,math.pi/2)  # final footprint free
    assert not rotation_sweep_clear(g,f,0,0,0,math.pi/2)


def test_unknown_fail_closed():
    g=grid(unknown=True); f=FootprintRectangle(.55,.66,.405)
    assert not rotation_sweep_clear(g,f,0,0,0,0)
    assert rotation_sweep_clear(g,f,0,0,0,0,unknown_is_obstacle=False)


def test_off_map_rejected():
    g=grid(width=25,height=25,resolution=.05,origin_x=0,origin_y=0)
    f=FootprintRectangle(.55,.66,.405)
    assert not rotation_sweep_clear(g,f,.2,.2,0,math.pi/2)


def test_rotated_grid_origin_supported():
    g=grid(origin_x=0,origin_y=-4,origin_yaw=math.pi/4); f=FootprintRectangle(.55,.66,.405)
    assert rotation_sweep_clear(g,f,0,0,0,math.pi/2)
    occupy_at(g,0,0)
    assert not rotation_sweep_clear(g,f,0,0,0,math.pi/2)


def test_invalid_grid_fail_closed():
    g=grid(); bad=GridSnapshot(g.frame,g.stamp_ns,g.width,g.height,g.resolution,
                               g.origin_x,g.origin_y,g.origin_yaw,[0])
    assert not rotation_sweep_clear(bad,FootprintRectangle(.55,.66,.405),0,0,0,1)


def test_core_alignment_gated_until_ros_authorizes():
    from adaptive_pure_pursuit_core import (
        AdaptivePurePursuitCore, PursuitConfig, CoreStepInput,
    )
    from adaptive_pure_pursuit_geometry import PathGeometry, PathPoint
    core = AdaptivePurePursuitCore(PursuitConfig())
    core.install_path(PathGeometry([PathPoint(0,0),PathPoint(0,2)],
                                   forward_only=True), 'map', True, 1)
    def inputs(allow, time):
        return CoreStepInput(robot_x=0, robot_y=0, robot_yaw=0,
                             measured_forward_speed=0, measured_lateral_speed=0,
                             measured_angular_speed=0, odometry_valid=True,
                             odom_sample_ns=int(time*1e9),
                             dt=.1, now_steady_s=time,
                             alignment_execution_allowed=allow)
    held=core.step(inputs(False,.1))
    assert held.state == 'WAITING_FOR_ALIGNMENT_SAFETY'
    assert held.command.linear == 0 and held.command.angular == 0
    assert abs(held.alignment_target_yaw - math.pi/2) < 0.1
    assert not core.alignment_stop_confirmed(inputs(False,.1))
    assert not core.alignment_stop_confirmed(inputs(False,.2))
    assert core.alignment_stop_confirmed(inputs(False,.3))
    allowed=core.step(inputs(True,.4))
    assert allowed.state == 'ALIGNING_TO_PATH'
    assert allowed.command.angular > 0
