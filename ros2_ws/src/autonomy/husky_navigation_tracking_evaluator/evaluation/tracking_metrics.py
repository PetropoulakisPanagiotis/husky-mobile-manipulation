"""Pure-Python geometry/statistics. No ROS dependency; suitable for unit tests."""
from __future__ import annotations

from bisect import bisect_left, bisect_right
from math import atan2, cos, hypot, isfinite, pi, sin, sqrt
from statistics import mean, median
from typing import Optional


def wrap(a: float) -> float:
    return (a + pi) % (2.0 * pi) - pi


def yaw_of_quaternion(q: tuple[float, float, float, float]) -> float:
    x, y, z, w = q
    return atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def length(points: list[dict]) -> float:
    return sum(hypot(b['x']-a['x'], b['y']-a['y']) for a,b in zip(points, points[1:]))


def summary(values: list[float]) -> dict:
    values = sorted(float(v) for v in values if v is not None and isfinite(v))
    if not values:
        return {'n': 0, 'mean': None, 'rmse': None, 'p50': None, 'p95': None, 'max': None}
    def pct(p):
        u=(len(values)-1)*p; lo=int(u); hi=min(lo+1,len(values)-1)
        return values[lo]*(1-(u-lo))+values[hi]*(u-lo)
    return {'n':len(values),'mean':mean(values),'rmse':sqrt(mean([x*x for x in values])),
            'p50':median(values),'p95':pct(.95),'max':values[-1]}


def duration_above(rows: list[dict], key: str, limit: float, max_interval: float = .5) -> dict:
    """Sample-held, clipped durations; skip long measurement gaps."""
    good=bad=0.0
    for a,b in zip(rows, rows[1:]):
        dt=(b['t_ns']-a['t_ns'])*1e-9
        if dt<=0 or dt>max_interval: continue
        v=a.get(key)
        if v is None or not isfinite(v): continue
        if abs(v)>limit: bad+=dt
        else: good+=dt
    return {'observed_s':good+bad,'above_s':bad,
            'above_pct':100*bad/(good+bad) if good+bad>0 else None}


class ProgressProjector:
    """Bounded arc-length path association to avoid hopping across loops.

    This is a separate offline approximation, NOT byte-for-byte APP projection.
    Pass only ordered samples from one immutable (session_id,plan_id) generation.
    """
    def __init__(self, points: list[dict], max_distance: float=.75):
        self.points=[]; self.s=[0.0]; self.progress=0.0; self.last_t=None
        self.max_distance=max_distance
        for point in points:
            if not all(isfinite(point[k]) for k in ('x','y')): raise ValueError('non-finite path')
            if self.points and hypot(point['x']-self.points[-1]['x'],point['y']-self.points[-1]['y'])<1e-5:
                continue
            self.points.append(point)
            if len(self.points)>1:
                a,b=self.points[-2:]
                self.s.append(self.s[-1]+hypot(b['x']-a['x'],b['y']-a['y']))
        self.valid=len(self.points)>=2

    def project(self, x:float, y:float, t_ns:int) -> Optional[dict]:
        if not self.valid or not(isfinite(x) and isfinite(y)):return None
        # Conservative progress gate, including bounded slip-back allowance.
        dt=0.0 if self.last_t is None else max(0,(t_ns-self.last_t)*1e-9)
        if self.last_t is not None and dt>2.0: return None
        low=max(0.0,self.progress-.30)
        high=min(self.s[-1],self.progress+(1.00 if self.last_t is None else .40+1.00*dt))
        first=max(0,bisect_left(self.s,low)-1)
        last=min(len(self.points)-1,bisect_right(self.s,high))
        best=None
        for i in range(first,last):
            p,q=self.points[i],self.points[i+1]
            dx=q['x']-p['x'];dy=q['y']-p['y'];seg=self.s[i+1]-self.s[i]
            if seg<=0:continue
            t=max((low-self.s[i])/seg,0.0)
            u=min((high-self.s[i])/seg,1.0)
            if t>u:continue
            k=max(t,min(u,((x-p['x'])*dx+(y-p['y'])*dy)/(seg*seg)))
            px=p['x']+k*dx;py=p['y']+k*dy
            dist=hypot(x-px,y-py)
            yaw=None
            if p.get('yaw') is not None and q.get('yaw') is not None:
                yaw=wrap(p['yaw']+k*wrap(q['yaw']-p['yaw']))
            side=((dx*(y-py)-dy*(x-px))/seg)
            candidate={'s':self.s[i]+seg*k,'distance':dist,'signed_distance':side,
                       'reference_x':px,'reference_y':py,'reference_yaw':yaw}
            if best is None or dist<best['distance']:best=candidate
        if best is None or best['distance']>self.max_distance: return None
        self.progress=max(self.progress,best['s']);self.last_t=t_ns
        return best
