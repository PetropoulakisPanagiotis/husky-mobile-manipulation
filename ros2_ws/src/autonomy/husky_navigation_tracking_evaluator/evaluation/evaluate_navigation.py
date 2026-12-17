#!/usr/bin/env python3
"""Offline Husky tracking report from ROS 2 bags (never publishes ROS topics)."""
from __future__ import annotations
import argparse
from bisect import bisect_right
from collections import defaultdict
import csv
from datetime import datetime, timezone
import json
from math import degrees, hypot, isfinite
from pathlib import Path
import re
import sys

from bag_reader import read_bag
from tracking_metrics import ProgressProjector, duration_above, length, summary, wrap
from plot_results import create_plots

DEFAULT_NAMESPACE = 'husky'


def clean_name(name:str)->str:
    s=re.sub(r'[^A-Za-z0-9_-]+','_',name.strip()).strip('_')
    return s[:64] or 'evaluation'


def write_csv(path:Path,rows:list[dict],columns:list[str]):
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=columns,extrasaction='ignore');w.writeheader();w.writerows(rows)


def asof(rows,ts,idx=None,max_age_ns=None):
    """Past-only lookup using BAG receive timestamps; never uses future samples."""
    if not rows:return None
    if idx is None:idx=[r['t_ns'] for r in rows]
    k=bisect_right(idx,ts)-1
    if k<0:return None
    value=rows[k]
    if max_age_ns is not None and ts-value['t_ns']>max_age_ns:return None
    return value


def gen_intervals(plans,bag_end):
    """Create immutable plan windows, stop on empty invalidation; ignore stale ids."""
    result=[]; latest_id={};active=None
    for p in sorted(plans,key=lambda x:x['t_ns']):
        session=int(p['session_id']);pid=int(p['plan_id'])
        if session<=0 or pid<=0:continue
        if pid<=latest_id.get(session,0):continue
        latest_id[session]=pid
        if active is not None:
            active['end_ns']=p['t_ns']
            active['end_reason']='invalidated' if not p['points'] else 'superseded'
        active=None
        if p['points']:
            active={**p,'end_ns':bag_end,'end_reason':'end_of_recording'}
            result.append(active)
    return result


def evaluate_events(events,tf,frame,robot_frame,tf_max_age=.35,association_limit=.75):
    warnings=[]
    plan_events=events.get('plan',[])
    # All episode boundaries must be determined by recording time, not pose timestamps.
    all_rows=[r for series in events.values() for r in series]
    bag_end=max(max((r['t_ns'] for r in all_rows),default=0),
                max((row[0] for series in tf.dynamic.values() for row in series),default=0))+1
    plans=gen_intervals(plan_events,bag_end)
    if not plans:raise ValueError('No nonempty, positive-ID GlobalPlan generation found in the recording')
    if not events.get('odom'):
        warnings.append('localization/odometry missing: using platform/odom as velocity source if available; map pose still comes only from TF')
    odom=events.get('odom') or events.get('odom_platform',[])
    if not odom:
        # Last-resort TF timestamps, e.g., direct odom->base_footprint stamps.
        tfs=sorted({t for (parent,child), seq in tf.dynamic.items() if child==robot_frame for t,_,_ in seq})
        odom=[{'t_ns':t,'stamp_ns':t,'v':None,'w':None} for t in tfs]
        warnings.append('No odometry stream: pose sampled from TF child timestamps, velocity comparison unavailable')
    if not odom:warnings.append('No odometry or usable robot-frame TF samples; path tracking metrics unavailable')
    tables={k:([r['t_ns'] for r in v],v) for k,v in events.items()}
    def get(key,t,age=None):
        times,rows=tables.get(key,([],[]))
        return asof(rows,t,times,None if age is None else int(age*1e9))

    samples=[]; event_rows=[]; metrics=[]; run_plots=[]
    for gen in plans:
        sid,pid=gen['session_id'],gen['plan_id'];start,end=gen['t_ns'],gen['end_ns'];points=gen['points']
        key=f'{sid}:{pid}'
        if gen['frame']!=frame:
            warnings.append(f'plan {key} frame {gen["frame"]!r} != requested {frame!r}: no tracking geometry or TF comparison')
        projector=ProgressProjector(points,max_distance=association_limit) if gen['frame']==frame else None
        seen_stamp=set();local=[];previous_pose=None;travel=0.0;distance_segments=0;pose_n=0
        for od in odom:
            t=od['t_ns']
            if not(start<=t<end):continue
            ts=od['stamp_ns']
            if ts in seen_stamp:continue
            seen_stamp.add(ts)
            pose=tf.pose(frame,robot_frame,ts,tf_max_age)
            if pose:pose_n+=1
            st=get('state',t)
            state=str(st['value']) if st else 'UNKNOWN'
            enabled=get('enabled',t)
            enabled_val=bool(enabled['value']) if enabled else None
            calc=None
            if pose and projector is not None:
                calc=projector.project(pose['x'],pose['y'],ts)
            if pose and previous_pose and 0<(t-previous_pose[0])<=500_000_000:
                travel+=hypot(pose['x']-previous_pose[1]['x'],pose['y']-previous_pose[1]['y'])
                distance_segments+=1
            previous_pose=(t,pose) if pose else None
            app_e=get('app_xy',t,.15);app_y=get('app_yaw',t,.15)
            def err(row):
                if row and isinstance(row['value'],(int,float)) and isfinite(row['value']):return float(row['value'])
                return None
            c_app=get('cmd_app',t,.25);c_mux=get('cmd_mux',t,.25)
            c_safe=get('cmd_safety',t,.25);c_plat=get('cmd_platform',t,.25)
            # Never carry a previous plan generation's controller error into this one.
            if app_e is not None and app_e['t_ns'] < start: app_e = None
            if app_y is not None and app_y['t_ns'] < start: app_y = None
            xy=err(app_e);yaw=err(app_y)
            is_tracking=state in ('TRACKING_FORWARD','TRACKING_REVERSE') and enabled_val is not False
            row={
              'session_id':sid,'plan_id':pid,'t_ns':t,'t_rel_s':(t-start)/1e9,
              'robot_x_m':pose['x'] if pose else None,'robot_y_m':pose['y'] if pose else None,
              'robot_yaw_deg':degrees(pose['yaw']) if pose else None,
              'ref_x_m':calc['reference_x'] if calc else None,'ref_y_m':calc['reference_y'] if calc else None,
              'ref_yaw_deg':degrees(calc['reference_yaw']) if calc and calc['reference_yaw'] is not None else None,
              'reference_s_m':calc['s'] if calc else None,
              'offline_xy_error_m':calc['distance'] if calc else None,
              'offline_signed_error_m':calc['signed_distance'] if calc else None,
              'offline_yaw_error_deg':degrees(wrap(calc['reference_yaw']-pose['yaw'])) if calc and pose and calc['reference_yaw'] is not None else None,
              'app_xy_error_m':xy,'app_yaw_error_deg':degrees(yaw) if yaw is not None else None,
              'state':state,'enabled':enabled_val,'is_tracking':is_tracking,
              'cmd_app_v_mps':c_app['v'] if c_app else None,'cmd_app_w_radps':c_app['w'] if c_app else None,
              'cmd_mux_v_mps':c_mux['v'] if c_mux else None,'cmd_mux_w_radps':c_mux['w'] if c_mux else None,
              'cmd_safety_v_mps':c_safe['v'] if c_safe else None,'cmd_safety_w_radps':c_safe['w'] if c_safe else None,
              'cmd_platform_v_mps':c_plat['v'] if c_plat else None,'cmd_platform_w_radps':c_plat['w'] if c_plat else None,
              'odom_v_mps':od['v'],'odom_w_radps':od['w']}
            local.append(row);samples.append(row)
        track=[r for r in local if r['is_tracking']]
        # Primary XY/yaw accuracy: controller's progress-gated metric. Offline
        # alternative is marked separately and should NOT be mixed with controller telemetry.
        def vals(rows,col,absol=False):
            return [abs(r[col]) if absol else r[col] for r in rows if r[col] is not None and isfinite(r[col])]
        completion=[c for c in events.get('completion',[])
                    if c['session_id']==sid and c['plan_id']==pid and start<=c['t_ns']<=end]
        reached=next((c for c in reversed(completion) if c['reached']),None)
        # Controller result is evidence of reported completion, not independent verification.
        outcome='CONTROLLER_REPORTED_REACHED' if reached else 'UNKNOWN'
        if gen['end_reason'] in ('superseded','invalidated') and not reached:outcome='NOT_COMPLETED_BEFORE_'+gen['end_reason'].upper()
        def raw_metric(which):
            data=[]
            for e in events.get(which,[]):
                t=e['t_ns'];v=e['value']
                if not(start<=t<end) or not isinstance(v,(float,int)) or not isfinite(v):continue
                st=get('state',t); enabled=get('enabled',t)
                state=str(st['value']) if st else 'UNKNOWN'
                data.append({'t_ns':t,'t_rel_s':(t-start)*1e-9,'value':float(v),
                             'state':state,'is_tracking':state in ('TRACKING_FORWARD','TRACKING_REVERSE') and (enabled is None or bool(enabled['value']))})
            return data
        raw_xy=raw_metric('app_xy');raw_yaw=raw_metric('app_yaw')
        peak_e=max(raw_yaw,key=lambda r:abs(r['value']),default=None)
        reported_peaks=[r['value'] for r in events.get('app_yaw_peak',[])
                        if start<=r['t_ns']<end and isinstance(r['value'],(float,int)) and isfinite(r['value'])]
        sm={
          'session_id':sid,'plan_id':pid,'start_ns':start,'end_ns':end,
          'end_reason':gen['end_reason'],'path_frame':gen['frame'],
          'planned_distance_m':length(points),'estimated_travel_m':travel if distance_segments>0 else None,'n_distance_segments':distance_segments,
          'recorded_window_s':max(0,(end-start)*1e-9),'n_pose_valid':pose_n,'n_samples':len(local),
          'n_tracking_samples':len(track),'tracking_time_observed_s':duration_above([{'t_ns':r['t_ns'],'error':r['value']} for r in raw_xy if r['is_tracking']],'error',.075)['observed_s'],
          'n_app_tracking_xy_samples':sum(r['is_tracking'] for r in raw_xy),
          'n_app_tracking_yaw_samples':sum(r['is_tracking'] for r in raw_yaw),
          'app_xy_tracking_m':summary([r['value'] for r in raw_xy if r['is_tracking']]),
          'app_abs_yaw_tracking_deg':summary([abs(degrees(r['value'])) for r in raw_yaw if r['is_tracking']]),
          'offline_xy_tracking_m':summary(vals(track,'offline_xy_error_m')),
          'offline_abs_yaw_tracking_deg':summary(vals(track,'offline_yaw_error_deg',True)),
          'app_xy_all_states_m':summary([r['value'] for r in raw_xy]),
          'app_abs_yaw_all_states_deg':summary([abs(degrees(r['value'])) for r in raw_yaw]),
          'xy_above_0p10m':duration_above([{'t_ns':r['t_ns'],'error':r['value']} for r in raw_xy if r['is_tracking']],'error',.10),
          'yaw_above_20deg':duration_above([{'t_ns':r['t_ns'],'error':degrees(r['value'])} for r in raw_yaw if r['is_tracking']],'error',20),
          'controller_outcome':outcome,
          'reported_goal_xy_m':reached['xy_error_m'] if reached and reached['error_valid'] and isfinite(reached['xy_error_m']) else None,
          'reported_goal_yaw_deg':degrees(reached['yaw_error_rad']) if reached and reached['error_valid'] and isfinite(reached['yaw_error_rad']) else None,
          'no_independent_ground_truth':True,
          'app_peak_yaw_reported_deg':degrees(max(reported_peaks)) if reported_peaks else None,
          'app_max_current_yaw_all_states_deg':degrees(abs(peak_e['value'])) if peak_e else None,
          'app_max_current_yaw_state':peak_e['state'] if peak_e else None,
          'app_max_current_yaw_time_s':peak_e['t_rel_s'] if peak_e else None,
        }
        sm['app_offline_xy_mean_abs_difference_m']= (sum(abs(a['app_xy_error_m']-a['offline_xy_error_m']) for a in track if a['app_xy_error_m'] is not None and a['offline_xy_error_m'] is not None)/
          max(1,sum(1 for a in track if a['app_xy_error_m'] is not None and a['offline_xy_error_m'] is not None)))
        metrics.append(sm)
        run_plots.append({'key':key,'points':points,'samples':local,'raw_xy':raw_xy,'raw_yaw':raw_yaw,'summary':sm})
        event_rows.append({'t_ns':start,'event':'PLAN_BEGIN','session_id':sid,'plan_id':pid,'detail':f'{len(points)} poses'})
        event_rows.append({'t_ns':end,'event':'PLAN_END','session_id':sid,'plan_id':pid,'detail':gen['end_reason']})
        for c in completion:
            event_rows.append({'t_ns':c['t_ns'],'event':'CONTROLLER_COMPLETION','session_id':sid,'plan_id':pid,
                               'detail':'reported reached' if c['reached'] else 'reported not reached'})
        for k in ('replan','terminal_replan'):
            for e in events.get(k,[]):
                if start<=e['t_ns']<end:
                    event_rows.append({'t_ns':e['t_ns'],'event':k.upper(),'session_id':sid,'plan_id':pid,'detail':str(e['value'])})
        if pose_n==0:warnings.append(f'plan {key}: no valid map -> {robot_frame} TF at odometry timestamps; map-frame plots will be unavailable')
        if not any(r['is_tracking'] for r in raw_xy):warnings.append(f'plan {key}: no finite controller XY samples while TRACKING; check controller state, enabled flag and recorded diagnostics')
    event_rows.sort(key=lambda r:r['t_ns'])
    return metrics,samples,event_rows,run_plots,list(dict.fromkeys(warnings))


def make_evaluation(bag_path:Path,output:Path,namespace=DEFAULT_NAMESPACE,frame='map',robot_frame='base_footprint',
                    tf_max_age=.35,association_limit=.75,label=None):
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    events,tf,topics=read_bag(Path(bag_path),namespace)
    metrics,samples,history,graphs,warnings=evaluate_events(events,tf,frame,robot_frame,tf_max_age,association_limit)
    fieldnames=list(samples[0].keys()) if samples else [
        'session_id','plan_id','t_ns','t_rel_s','state','app_xy_error_m','app_yaw_error_deg']
    write_csv(output/'samples.csv',samples,fieldnames)
    cols=['session_id','plan_id','t_ns','event','detail']
    write_csv(output/'events.csv',history,cols)
    flat=[]
    for m in metrics:
        row={k:v for k,v in m.items() if not isinstance(v,dict)}
        for k,v in m.items():
            if isinstance(v,dict):
                for n,num in v.items():row[f'{k}_{n}']=num
        flat.append(row)
    write_csv(output/'plans.csv',flat,list(dict.fromkeys(k for row in flat for k in row)))
    metadata={'version':'1.0','created_utc':datetime.now(timezone.utc).isoformat(),
              'label':label or Path(bag_path).name,'namespace':namespace,'bag':str(Path(bag_path).resolve()),
              'global_frame':frame,'robot_frame':robot_frame,
              'method':'progress-bounded offline projection with separate controller telemetry',
              'pose_source':f'fresh timestamped {frame}->{robot_frame} TF reconstructed from bag; localization estimate, not ground truth',
              'warnings':warnings,'topics_found':topics,'n_plans':len(metrics),'n_samples':len(samples),
              'plans':metrics}
    (output/'summary.json').write_text(json.dumps(metadata,indent=2,allow_nan=False))
    create_plots(output/'plots',graphs)
    return metadata


def main(argv=None):
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('--bag',type=Path,required=True,help='rosbag2 directory containing metadata.yaml and storage files')
    a.add_argument('--output',type=Path,required=True,help='fresh report directory')
    a.add_argument('--namespace',default=DEFAULT_NAMESPACE)
    a.add_argument('--frame',default='map')
    a.add_argument('--robot-frame',default='base_footprint')
    a.add_argument('--tf-max-age',type=float,default=.35)
    a.add_argument('--association-limit',type=float,default=.75)
    a.add_argument('--label',default=None)
    args=a.parse_args(argv)
    if not(.05<=args.tf_max_age<=5 and .05<=args.association_limit<=5):a.error('invalid TF age or association limit')
    try:
        meta=make_evaluation(args.bag,args.output,args.namespace,args.frame,args.robot_frame,
                             args.tf_max_age,args.association_limit,args.label)
    except Exception as e:
        print(f'EVALUATION FAILED: {e}',file=sys.stderr);return 1
    print(f'Wrote {len(meta["plans"])} plan reports to {args.output}')
    if meta['warnings']:
        for w in meta['warnings']:print('WARNING:',w)
    return 0


if __name__=='__main__':sys.exit(main())
