#!/usr/bin/env python3
"""Local-only read-only report browser + ROS bag ZIP/folder submission."""
from __future__ import annotations
import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path, PurePosixPath
import shutil
import stat
import threading
import uuid
import zipfile
from flask import Flask, abort, flash, redirect, render_template_string, request, send_from_directory, url_for
from werkzeug.utils import secure_filename
from evaluate_navigation import DEFAULT_NAMESPACE, make_evaluation, clean_name

app=Flask(__name__)
app.secret_key=os.urandom(32)
app.config['MAX_CONTENT_LENGTH']=10*1024**3 # upload cap; zip-bomb defense separately
ROOT=Path(os.environ.get('HUSKY_EVAL_ROOT',str(Path.home()/'husky_evaluations'))).expanduser().resolve()
ROOT.mkdir(parents=True,exist_ok=True)

CSS='''
:root{color-scheme:dark;font-family:system-ui,Arial,sans-serif;background:#101522;color:#edf1f7}
*{box-sizing:border-box}body{margin:0;display:flex;min-height:100vh}aside{width:276px;min-width:240px;background:#161e2d;border-right:1px solid #334055;padding:22px;overflow:auto;height:100vh;position:sticky;top:0}main{flex:1;max-width:1250px;padding:30px;margin:auto}a{color:#95c9ff;text-decoration:none}a:hover{text-decoration:underline}ul{list-style:none;padding-left:10px}li{padding:7px 0}h1{font-size:1.65rem}h2{font-size:1.2rem;margin-top:28px}small,.muted{color:#a4b3c7} .card{border:1px solid #34435b;border-radius:12px;background:#1b2637;padding:18px;margin:15px 0} .layout{display:grid;grid-template-columns:repeat(auto-fit,minmax(180px,1fr));gap:12px}.metric{font-size:1.5rem;font-weight:650;margin:7px 0}.tag{display:inline-block;border-radius:6px;padding:3px 8px;background:#2b3c55;font-size:.8rem}.warning{color:#ffcf95}input,button,select{display:block;max-width:100%;padding:11px;border-radius:7px;background:#111b2a;color:#fff;border:1px solid #526482;margin:9px 0;width:100%}button{background:#2769ad;cursor:pointer;font-weight:650}button:hover{background:#317dc8}figure{margin:12px 0}figure img{display:block;width:100%;background:#fff;border-radius:9px}figcaption{padding:9px;color:#b6c8d8}table{width:100%;border-collapse:collapse}td,th{padding:8px;border-bottom:1px solid #364558;text-align:left;vertical-align:top}details{margin:12px 0}pre{white-space:pre-wrap;overflow-wrap:anywhere}.chips a{display:inline-block;margin:4px 10px 4px 0}.notice{background:#1d3957;padding:11px;border-radius:7px}@media(max-width:760px){body{display:block}aside{position:static;width:100%;height:auto}main{padding:16px}}
'''
TEMPLATE='''<!doctype html><html><head><meta charset="UTF-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>Husky evaluation</title><style>{{ css }}</style></head><body>
<aside><h2>Husky evaluations</h2><p class="muted">Offline ROS 2 bag reports</p><p><a href="{{ url_for('home') }}">+ New evaluation</a></p>
<ul>{% for item in items %}<li><a href="{{ url_for('view',eid=item.name) }}">▸ {{ item.title }}</a><br><small>{{ item.status }} · {{ item.name }}</small></li>{% else %}<li class="muted">No evaluations yet</li>{% endfor %}</ul>
<p><small>Folder: {{ root }}</small></p></aside><main>
{% with messages=get_flashed_messages() %}{% if messages %}<div class="notice">{% for m in messages %}{{m}}<br>{% endfor %}</div>{% endif %}{% endwith %}
{% if mode=='home' %}
<h1>New navigation evaluation</h1><p>Analyze a bag without running any ROS motion nodes. Results remain on this computer.</p>
<div class="card"><form action="{{url_for('submit')}}" method="post" enctype="multipart/form-data" onsubmit="this.querySelector('button').disabled=true;this.querySelector('button').textContent='Preparing evaluation…';">
<label>Evaluation label<input name="label" placeholder="corridor_lattice_trial_01"></label>
<label>Robot namespace<input name="namespace" value="{{ default_namespace }}" required></label>
<label>ROS bag folder (path accessible to this web server)<input name="bag_path" placeholder="~/rosbags/corridor_01"></label>
<p class="muted">OR select a ROS bag ZIP containing metadata.yaml and .db3 / .mcap segments.</p>
<label>ZIP upload<input type="file" name="bag_zip" accept=".zip"></label>
<button type="submit">Start analysis</button></form></div>
<p class="muted">Keep the server on localhost. Uploads stay local. A ROS 2 Humble environment with your workspace sourced is required to process bags.</p>
{% else %}
<h1>{{ name }}</h1><p><span class="tag">{{status.get('state','UNKNOWN')}}</span> {{status.get('label','')}}</p>
{% if status.get('state')=='RUNNING' %}<p>Reading bag and generating statistics. This page refreshes automatically.</p><script>setTimeout(()=>location.reload(),3500);</script>
{% elif status.get('state')=='ERROR' %}<div class="card warning">Evaluation failed: {{status.get('message','Unknown failure')}}</div>
{% elif report %}
<p class="muted">{{report.n_plans}} accepted plan generation(s), {{report.n_samples}} sampled records · Estimated poses come from TF, not ground truth.</p>
<div class="chips"><a href="{{url_for('artifact',eid=name,filename='summary.json')}}">summary.json</a><a href="{{url_for('artifact',eid=name,filename='plans.csv')}}">plans.csv</a><a href="{{url_for('artifact',eid=name,filename='samples.csv')}}">samples.csv</a><a href="{{url_for('artifact',eid=name,filename='events.csv')}}">events.csv</a></div>
{% if report.warnings %}<details open><summary>Warnings ({{report.warnings|length}})</summary><ul>{%for w in report.warnings%}<li class="warning">{{w}}</li>{%endfor%}</ul></details>{%endif%}
{% for p in report.plans %}
<h2>Session {{p.session_id}} · Plan {{p.plan_id}}</h2><p><span class="tag">{{p.controller_outcome}}</span> <span class="muted">{{p.end_reason}}</span></p>
<div class="layout">
<div class="card"><small>Planned distance</small><div class="metric">{{ '%.2f'|format(p.planned_distance_m) }} m</div></div>
<div class="card"><small>Estimated traveled distance</small><div class="metric">{{ ('%.2f m'|format(p.estimated_travel_m)) if p.estimated_travel_m is not none else 'N/A' }}</div></div>
<div class="card"><small>Tracking XY RMSE (controller)</small><div class="metric">{{ '%.3f'|format(p.app_xy_tracking_m.rmse) if p.app_xy_tracking_m.rmse is not none else 'N/A' }} m</div></div>
<div class="card"><small>Tracking yaw p95 (controller)</small><div class="metric">{{ '%.1f'|format(p.app_abs_yaw_tracking_deg.p95) if p.app_abs_yaw_tracking_deg.p95 is not none else 'N/A' }}°</div></div>
<div class="card"><small>Peak tracking yaw (controller)</small><div class="metric">{{ '%.1f'|format(p.app_abs_yaw_tracking_deg.max) if p.app_abs_yaw_tracking_deg.max is not none else 'N/A' }}°</div></div>
<div class="card"><small>Tracking observations</small><div class="metric">{{p.n_tracking_samples}}</div></div>
</div>
<details><summary>All statistics for this plan</summary><div class="card"><table>{%for key,value in p.items()%}<tr><th>{{key}}</th><td>{%if value is mapping%}<pre>{{value|tojson(indent=2)}}</pre>{%else%}{{value}}{%endif%}</td></tr>{%endfor%}</table></div></details>
{% for plot,desc in [('trajectory','Planned versus estimated trajectory'),('xy_error','Cross-track error'),('yaw_error','Yaw error'),('velocity','Commanded versus measured speed'),('states','Controller states')] %}
<figure><img loading="lazy" src="{{url_for('artifact',eid=name,filename='plots/'~p.session_id~'_'~p.plan_id~'_'~plot~'.png')}}" alt="{{desc}}"><figcaption>{{desc}} · <a href="{{url_for('artifact',eid=name,filename='plots/'~p.session_id~'_'~p.plan_id~'_'~plot~'.png')}}" download>Save PNG</a></figcaption></figure>
{%endfor%}
{%endfor%}
{%else%}<p>Evaluation created, but no complete report is available yet. Refresh the page.</p>{%endif%}
{%endif%}
</main></body></html>'''


def read_json(p,default):
    try:return json.loads(p.read_text())
    except (OSError,ValueError):return default


def write_state(dest,state,label,message=''):
    tmp=dest/'status.tmp'
    tmp.write_text(json.dumps({'state':state,'label':label,'message':str(message),'updated_utc':datetime.now(timezone.utc).isoformat()}))
    tmp.replace(dest/'status.json')


def all_evaluations():
    entries=[]
    for dest in ROOT.iterdir():
        if not dest.is_dir() or dest.name.startswith('_'):continue
        status=read_json(dest/'status.json',{})
        entries.append({'name':dest.name,'title':status.get('label',dest.name),'status':status.get('state','UNKNOWN')})
    return sorted(entries,key=lambda x:x['name'],reverse=True)


def extract_zip_safe(src,dest):
    dest.mkdir(parents=True,exist_ok=True)
    count=0;total=0
    with zipfile.ZipFile(src) as f:
        for info in f.infolist():
            count+=1;total+=info.file_size
            if count>2000 or total>18*1024**3:raise ValueError('ZIP exceeds allowed file count or expanded size')
            name=info.filename.replace('\\','/')
            path=PurePosixPath(name)
            if path.is_absolute() or '..' in path.parts or any(p=='' for p in path.parts) or '\x00' in name:
                raise ValueError('Unsafe ZIP archive path')
            if stat.S_ISLNK(info.external_attr>>16):raise ValueError('ZIP symlinks not allowed')
            target=(dest/str(path)).resolve()
            if not target.is_relative_to(dest.resolve()):raise ValueError('Unsafe ZIP destination')
            if info.is_dir():target.mkdir(parents=True,exist_ok=True)
            else:
                target.parent.mkdir(parents=True,exist_ok=True)
                with f.open(info) as reader,target.open('wb') as writer:shutil.copyfileobj(reader,writer)
    found=[p.parent for p in dest.rglob('metadata.yaml')]
    if len(found)!=1:raise ValueError(f'ZIP must contain exactly one rosbag metadata.yaml (found {len(found)})')
    return found[0]


def process(dest,bag,label,namespace):
    try:
        make_evaluation(bag,dest,namespace=namespace,label=label)
        write_state(dest,'DONE',label)
    except Exception as e:
        write_state(dest,'ERROR',label,str(e))


@app.get('/')
def home():return render_template_string(TEMPLATE,css=CSS,mode='home',default_namespace=DEFAULT_NAMESPACE,items=all_evaluations(),root=str(ROOT))


@app.post('/submit')
def submit():
    label=clean_name(request.form.get('label','evaluation'))
    namespace=request.form.get('namespace',DEFAULT_NAMESPACE).strip().strip('/')
    if not namespace or not all(c.isalnum() or c in '_/' for c in namespace):abort(400,'Invalid namespace')
    file=request.files.get('bag_zip')
    folder=request.form.get('bag_path','').strip()
    if not folder and (file is None or not file.filename):abort(400,'Provide a ROS bag folder path or ZIP upload')
    ident=datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+label+'_'+uuid.uuid4().hex[:6]
    dest=ROOT/ident;dest.mkdir(parents=True)
    try:
        if file is not None and file.filename:
            if not file.filename.lower().endswith('.zip'):raise ValueError('Only ZIP uploads supported')
            inbox=ROOT/'_uploads'/ident;inbox.mkdir(parents=True,exist_ok=True)
            uploaded=inbox/'recording.zip';file.save(uploaded)
            bag=extract_zip_safe(uploaded,inbox/'unpacked')
            # ROS bag is read after upload, so keep the extracted directory until completed.
        else:
            bag=Path(folder).expanduser().resolve()
            if not bag.is_dir():raise ValueError('The entered bag folder does not exist on this computer')
        write_state(dest,'RUNNING',label)
        threading.Thread(target=process,args=(dest,bag,label,namespace),daemon=True).start()
    except Exception as e:
        write_state(dest,'ERROR',label,str(e))
    return redirect(url_for('view',eid=ident))


@app.get('/evaluation/<eid>')
def view(eid):
    dest=ROOT/eid
    if dest.name!=eid or not dest.is_dir() or eid.startswith('_'):abort(404)
    status=read_json(dest/'status.json',{'state':'UNKNOWN'})
    report=read_json(dest/'summary.json',None)
    return render_template_string(TEMPLATE,css=CSS,mode='view',items=all_evaluations(),root=str(ROOT),name=eid,status=status,report=report)


@app.get('/evaluation/<eid>/file/<path:filename>')
def artifact(eid,filename):
    dest=ROOT/eid
    path=PurePosixPath(filename)
    if dest.name!=eid or not dest.is_dir() or path.is_absolute() or '..' in path.parts:abort(404)
    allowed=(filename in ('summary.json','plans.csv','samples.csv','events.csv') or
             (len(path.parts)==2 and path.parts[0]=='plots' and path.suffix=='.png'))
    if not allowed:abort(404)
    return send_from_directory(dest,filename,as_attachment=filename.endswith('.csv') or filename.endswith('.json'))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',type=int,default=8765)
    args=parser.parse_args()
    # In-flight threads do not survive restarts. Never claim their outputs finished.
    for item in all_evaluations():
        if item['status']=='RUNNING':
            dest=ROOT/item['name']; write_state(dest,'INTERRUPTED',item['title'],'Server restarted before evaluation completed; resubmit the bag')
    print(f'Local Husky evaluator: http://localhost:{args.port}/')
    app.run(host='127.0.0.1',port=args.port,debug=False,threaded=True,use_reloader=False)


if __name__=='__main__':main()
