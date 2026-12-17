"""Save diagnostic PNG figures; no interactive plotting dependency."""
from __future__ import annotations
from pathlib import Path
from math import isfinite


def create_plots(folder:Path,groups:list[dict]):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    folder.mkdir(parents=True,exist_ok=True)
    for group in groups:
        idstr=group['key'].replace(':','_'); rows=group['samples'];pts=group['points']
        def pairs(col):return [(r['t_rel_s'],r[col]) for r in rows if r[col] is not None and isfinite(r[col])]
        def trace(ax,col,label):
            pts2=pairs(col)
            if pts2:ax.plot([p[0] for p in pts2],[p[1] for p in pts2],label=label)
        def save(fig,name):
            fig.tight_layout();fig.savefig(folder/f'{idstr}_{name}.png',dpi=160);plt.close(fig)
        fig,ax=plt.subplots(figsize=(8,6))
        if pts:ax.plot([p['x'] for p in pts],[p['y'] for p in pts],linestyle='--',label='Accepted planned path')
        xy=[(r['robot_x_m'],r['robot_y_m']) for r in rows if r['robot_x_m'] is not None and r['robot_y_m'] is not None]
        if xy:ax.plot([p[0] for p in xy],[p[1] for p in xy],label='Actual estimated map path')
        ax.set(xlabel='Map X (m)',ylabel='Map Y (m)',title=f'Plan {group["key"]}: planned vs estimated trajectory');ax.axis('equal');ax.grid(True);ax.legend(loc='best');save(fig,'trajectory')
        fig,ax=plt.subplots(figsize=(9,4))
        if group.get('raw_xy'):
            ax.plot([r['t_rel_s'] for r in group['raw_xy']],[r['value'] for r in group['raw_xy']],label='Controller tracking error (m)')
        trace(ax,'offline_xy_error_m','Independent bounded projection (m)')
        ax.axhline(.10,linestyle=':',label='0.10 m reference threshold')
        ax.set(xlabel='Time since plan (s)',ylabel='XY error (m)',title=f'Plan {group["key"]}: lateral/path deviation');ax.grid(True);ax.legend(loc='best');save(fig,'xy_error')
        fig,ax=plt.subplots(figsize=(9,4))
        if group.get('raw_yaw'):
            from math import degrees
            ax.plot([r['t_rel_s'] for r in group['raw_yaw']],[degrees(r['value']) for r in group['raw_yaw']],label='Controller yaw error (deg)')
        trace(ax,'offline_yaw_error_deg','Offline approximate yaw error (deg)')
        ax.axhline(20,linestyle=':',label='±20° reference');ax.axhline(-20,linestyle=':')
        ax.set(xlabel='Time since plan (s)',ylabel='Yaw error (degrees)',title=f'Plan {group["key"]}: heading deviation');ax.grid(True);ax.legend(loc='best');save(fig,'yaw_error')
        fig,axes=plt.subplots(2,1,figsize=(10,7),sharex=True)
        for axis,unit,postfix in [(axes[0],'Linear velocity (m/s)','v_mps'),(axes[1],'Angular velocity (rad/s)','w_radps')]:
            for prefix,label in [('cmd_safety','Collision Monitor output'),
                                 ('cmd_app','Navigation output'),('cmd_mux','Twist Mux output'),
                                 ('cmd_platform','Platform controller output'),('odom','Odometry')]:
                plot=pairs(f'{prefix}_{postfix}')
                if plot:axis.plot([r[0] for r in plot],[r[1] for r in plot],label=label,linewidth=1.2)
            axis.set_ylabel(unit);axis.grid(True);axis.legend(loc='best',fontsize='x-small')
        axes[-1].set_xlabel('Time since plan (s)')
        fig.suptitle(f'Plan {group["key"]}: command chain vs measured twist');save(fig,'velocity')
        fig,ax=plt.subplots(figsize=(10,3.4))
        if rows:
            states=sorted(set(r['state'] for r in rows))
            index={s:i for i,s in enumerate(states)}
            ax.step([r['t_rel_s'] for r in rows],[index[r['state']] for r in rows],where='post')
            ax.set_yticks(list(range(len(states))),states)
        ax.set(xlabel='Time since plan (s)',title=f'Plan {group["key"]}: controller state');ax.grid(True,axis='x');save(fig,'states')
