"""ROS 2 Humble rosbag2 loader and bounded offline TF tree reconstruction.

Importing this module does not require ROS; read_bag() requires a sourced ROS 2
installation with rosbag2_py plus custom navigation_demo message definitions.
"""
from __future__ import annotations
from bisect import bisect_left
from collections import defaultdict
from dataclasses import dataclass
from math import acos, cos, hypot, isfinite, sin, sqrt
from pathlib import Path
import json

from tracking_metrics import yaw_of_quaternion


def norm_frame(s): return str(s).strip().lstrip('/')
def stamp_ns(s): return int(s.sec)*1_000_000_000+int(s.nanosec)


def normalized(q):
    size=sqrt(sum(x*x for x in q))
    if size<1e-10 or not isfinite(size): raise ValueError('invalid quaternion')
    return tuple(x/size for x in q)


def mul(a,b):
    x,y,z,w=a; X,Y,Z,W=b
    return (w*X+x*W+y*Z-z*Y,w*Y-x*Z+y*W+z*X,
            w*Z+x*Y-y*X+z*W,w*W-x*X-y*Y-z*Z)


def rot(q,v):
    x,y,z,w=q; vx,vy,vz=v
    # Rotation via t=2cross(q_xyz,v), v'=v+w*t+cross(q_xyz,t).
    tx=2*(y*vz-z*vy);ty=2*(z*vx-x*vz);tz=2*(x*vy-y*vx)
    return (vx+w*tx+(y*tz-z*ty), vy+w*ty+(z*tx-x*tz), vz+w*tz+(x*ty-y*tx))


def interpolate_q(a,b,k):
    dot=sum(v*w for v,w in zip(a,b))
    if dot<0: b=tuple(-v for v in b);dot=-dot
    if dot>.9995: return normalized(tuple(v+(w-v)*k for v,w in zip(a,b)))
    theta=acos(max(-1,min(1,dot))); s=sin(theta)
    return normalized(tuple((sin((1-k)*theta)*v+sin(k*theta)*w)/s for v,w in zip(a,b)))


def to_q(msg):return normalized((float(msg.x),float(msg.y),float(msg.z),float(msg.w)))


class TFHistory:
    def __init__(self):
        self.dynamic=defaultdict(list);self.static={};self._prepared=False

    def add(self, tf, fallback_ns:int, static:bool=False):
        parent=norm_frame(tf.header.frame_id);child=norm_frame(tf.child_frame_id)
        if not parent or not child or parent==child: return
        t=stamp_ns(tf.header.stamp)
        if t<=0 and not static: return  # no trustworthy dynamic timestamp
        q=to_q(tf.transform.rotation)
        v=(float(tf.transform.translation.x),float(tf.transform.translation.y),float(tf.transform.translation.z))
        if not all(isfinite(z) for z in v):return
        key=(parent,child)
        if static:
            old=self.static.get(key)
            if old is not None and (old[1]!=v or old[2]!=q):
                # Conflicting static transforms cannot be silently selected.
                self.static[key]=(None,None,None)
            else:self.static[key]=(0,v,q)
        else:self.dynamic[key].append((t,v,q))

    def prepare(self):
        for k,rows in self.dynamic.items():
            self.dynamic[k]=sorted({r[0]:r for r in rows}.values(),key=lambda a:a[0])
        self.times={k:[r[0] for r in v] for k,v in self.dynamic.items()}
        self.parents=defaultdict(list)
        for parent,child in set(self.dynamic)|set(self.static):self.parents[child].append((parent,child))
        self._prepared=True

    def _at(self,key,t_ns,max_age_ns):
        if key in self.static:
            s=self.static[key]
            return None if s[0] is None else (s[1],s[2])
        seq=self.dynamic[key];ts=self.times[key]
        i=bisect_left(ts,t_ns)
        if i<len(ts) and ts[i]==t_ns:return (seq[i][1],seq[i][2])
        if i>0 and i<len(ts) and t_ns-ts[i-1]<=max_age_ns and ts[i]-t_ns<=max_age_ns:
            a,b=seq[i-1],seq[i];k=(t_ns-a[0])/(b[0]-a[0])
            return (tuple(v+(w-v)*k for v,w in zip(a[1],b[1])),interpolate_q(a[2],b[2],k))
        # Past-only bounded sample hold; never use a future-only sample.
        if i>0 and t_ns-ts[i-1]<=max_age_ns:return seq[i-1][1],seq[i-1][2]
        return None

    def pose(self,frame:str,base:str,t_ns:int,max_age_sec:float=.35):
        """Return (map x,y,yaw); unavailable for missing, stale or ambiguous TF."""
        if not self._prepared:self.prepare()
        frame=norm_frame(frame);base=norm_frame(base)
        p=(0.,0.,0.);q=(0.,0.,0.,1.);child=base;seen=set()
        age_ns=int(max_age_sec*1e9)
        for _ in range(32):
            if child==frame:return {'x':p[0],'y':p[1],'yaw':yaw_of_quaternion(q)}
            if child in seen:return None
            seen.add(child)
            matches=[]
            for key in self.parents.get(child,[]):
                result=self._at(key,t_ns,age_ns)
                if result is not None:matches.append((key[0],result))
            if len(matches)!=1:return None
            parent,(dp,dq)=matches[0]
            rv=rot(dq,p)
            p=tuple(a+b for a,b in zip(dp,rv));q=normalized(mul(dq,q));child=parent
        return None


def bag_storage(path:Path)->str:
    if path.is_file():raise ValueError('Provide rosbag DIRECTORY (or upload a ZIP containing one), not an individual .db3')
    if not path.is_dir():raise FileNotFoundError(f'bag directory missing: {path}')
    meta=path/'metadata.yaml'
    if meta.exists():
        import re
        m=re.search(r'^\s*storage_identifier:\s*["\']?([a-zA-Z0-9_]+)',meta.read_text(errors='replace'),re.M)
        if m:return m.group(1)
    if list(path.glob('*.mcap')):return 'mcap'
    if list(path.glob('*.db3')):return 'sqlite3'
    raise ValueError('No ROS bag metadata.yaml, .db3 or .mcap files found')


def topic_map(namespace:str,topics):
    prefix='/'+namespace.strip('/')+'/'
    suffixes={
        'navigation/global_plan':'plan','navigation/global_plan_status':'manager_status',
        # Both simulators remap Twist Mux output here. cmd_vel and
        # safety/cmd_vel are separate inputs to the mux.
        'platform/cmd_vel_unstamped':'cmd_mux',
        'platform_velocity_controller/cmd_vel_out':'cmd_platform',
        'localization/odometry':'odom','platform/odom':'odom_platform',
        'platform/emergency_stop':'estop','tf':'tf','tf_static':'tf_static',
    }
    needed={prefix+k:v for k,v in suffixes.items()}
    needed.update({'/tf':'tf','/tf_static':'tf_static'})
    # Select one controller topic family for the whole bag to avoid counting data twice.
    controller={
        'completion':'completion','state':'state','enabled':'enabled',
        'tracking_error':'app_xy','tracking_yaw_error':'app_yaw',
        'tracking_error_peak':'app_xy_peak','tracking_yaw_error_peak':'app_yaw_peak',
        'tracking_slowdown_active':'slowdown','cmd_vel':'cmd_app',
        'cmd_vel_collision_filtered':'cmd_safety',
        'general_replan_request':'replan','terminal_replan_request':'terminal_replan',
    }
    source=prefix+'navigation_controller/'
    if not any(source+k in topics for k in controller):
        source=prefix+'adaptive_pure_pursuit/'
    needed.update({source+k:v for k,v in controller.items()})
    return needed


def read_bag(folder:Path,namespace:str):
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError as e:
        raise RuntimeError('Source /opt/ros/humble/setup.bash and your workspace install/setup.bash; rosbag2_py, rclpy and navigation_demo must be installed') from e
    events=defaultdict(list);tf=TFHistory();seen=set()
    reader=rosbag2_py.SequentialReader()
    options=rosbag2_py.StorageOptions(uri=str(folder),storage_id=bag_storage(folder))
    reader.open(options,rosbag2_py.ConverterOptions(input_serialization_format='cdr',output_serialization_format='cdr'))
    infos={m.name:m.type for m in reader.get_all_topics_and_types()}
    needed=topic_map(namespace,infos)
    plan_topic='/'+namespace.strip('/')+'/navigation/global_plan'
    if plan_topic not in infos:raise ValueError('Bag lacks '+plan_topic)
    type_cache={}
    while reader.has_next():
        topic,blob,t_ns=reader.read_next()
        typ=needed.get(topic)
        if not typ:continue
        if topic not in type_cache:
            type_cache[topic]=get_message(infos[topic])
        msg=deserialize_message(blob,type_cache[topic])
        seen.add(typ)
        if typ in ('tf','tf_static'):
            for tr in msg.transforms:
                try: tf.add(tr,t_ns,typ=='tf_static')
                except (ValueError, OverflowError):pass
            continue
        if typ=='plan':
            path=msg.path
            pts=[]
            for pose in path.poses:
                v=pose.pose.position;z=pose.pose.orientation
                try:yaw=yaw_of_quaternion(to_q(z))
                except ValueError:yaw=None
                pts.append({'x':float(v.x),'y':float(v.y),'yaw':yaw})
            events[typ].append({'t_ns':t_ns,'session_id':int(msg.session_id),'plan_id':int(msg.plan_id),
                                'frame':norm_frame(path.header.frame_id),'points':pts})
        elif typ=='completion':
            events[typ].append({'t_ns':t_ns,'session_id':int(msg.session_id),'plan_id':int(msg.plan_id),
                                 'reached':bool(msg.goal_reached),'error_valid':bool(msg.final_error_valid),
                                 'xy_error_m':float(msg.xy_error_m),'yaw_error_rad':float(msg.yaw_error_rad)})
        elif typ in ('cmd_app','cmd_mux','cmd_safety','cmd_platform'):
            twist=msg.twist if typ=='cmd_platform' else msg
            events[typ].append({'t_ns':t_ns,'v':float(twist.linear.x),'w':float(twist.angular.z)})
        elif typ in ('odom','odom_platform'):
            stamp=stamp_ns(msg.header.stamp)
            events[typ].append({'t_ns':t_ns,'stamp_ns':stamp if stamp>0 else t_ns,
                                'frame':norm_frame(msg.header.frame_id),
                                'child_frame':norm_frame(msg.child_frame_id),
                                'v':float(msg.twist.twist.linear.x),'w':float(msg.twist.twist.angular.z)})
        else:
            val=msg.data
            events[typ].append({'t_ns':t_ns,'value':val})
    for value in events.values():value.sort(key=lambda r:r['t_ns'])
    tf.prepare()
    return events,tf,sorted(seen)
