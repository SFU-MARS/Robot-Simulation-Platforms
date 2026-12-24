"""Visualize real V0 initialization against the unchanged joint reference."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap, SymLogNorm
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch, Polygon
import numpy as np

from benchmarks import a1_plot_style as style
from benchmarks.plot_theory_cases import vertices
from benchmarks.a_scenarios import load_profile
from benchmarks.a_theory_validation import write_json, comparison
from nav_core.sim.world import Box, World


def plot_case(root, name):
    d=json.loads((root/(name+'.json')).read_text());case=d['case'];g=d['grid']
    p=load_profile(d['robot']);scale=g['physical_length_per_model'];start=np.array(case['start'])
    theta=g['lo'][-1]+np.arange(g['shape'][-1])*g['dx'][-1]
    kt=int(np.argmin(abs(np.angle(np.exp(1j*(theta-start[2]))))))
    speeds=np.array(g['speeds'])*p.units.length/p.units.time
    speed=start[3] if len(start)==4 else p.model.v
    kv=int(np.argmin(abs(speeds-speed)))
    with np.load(root/(name+'.npz')) as z:
        fields={key:z[key][:,:,kv,kt].copy() for key in ['U','joint','union','inside']}
    x=(g['lo'][0]+np.arange(g['shape'][0])*g['dx'][0])*scale
    y=(g['lo'][1]+np.arange(g['shape'][1])*g['dx'][1])*scale
    xx,yy=np.meshgrid(x,y,indexing='ij')
    boxes=[vertices(b['center'],*b['half'],b['yaw']) for b in case['boxes']]
    rects=[vertices(np.array(r['center'])*scale,r['half_length']*scale,r['half_width']*scale,r['beta']) for r in d['rectangles']]
    pts=np.vstack(boxes+rects+[start[None,:2]])
    negative=(fields['joint']<0)|(fields['U']<0)|(fields['union']<0)
    if negative.any():pts=np.vstack([pts,np.column_stack([xx[negative],yy[negative]])])
    lo=pts.min(0)-p.footprint_radius*1.2;hi=pts.max(0)+p.footprint_radius*1.2
    mid=(lo+hi)/2;span=max(hi-lo);bounds=(mid-span/2,mid+span/2)
    label='Burger' if d['robot']=='burger' else 'Forward-only QBot'
    fig,axes=plt.subplots(2,2,figsize=(12.6,11.4))
    fig.subplots_adjust(left=.07,right=.97,top=.87,bottom=.18,hspace=.26,wspace=.15)
    fig.suptitle(f"{label} {name.rsplit('_',1)[-1]} | Actual exported V0 reuse",fontsize=17,y=.98)
    fig.text(.5,.945,f"Initial: ({start[0]:.3f}, {start[1]:.3f}) m, heading={np.rad2deg(start[2]):.1f} deg, v={speed:.3f} m/s",ha='center',fontsize=10)
    fig.text(.5,.918,f"Native slice: heading={np.rad2deg(theta[kt]):.1f} deg, v={speeds[kv]:.3f} m/s | full-grid G update, tol=1e-6",ha='center',fontsize=10)
    titles=['A  Unchanged ideal geometry','B  Actual V0 initializer (terminal-capped)',
            'C  After complete-grid update','D  Final value error over FULL domain']
    stats={}
    for i,(ax,title) in enumerate(zip(axes.flat,titles)):
        ax.set_title(title,loc='left',fontsize=11,weight='bold')
        ax.set(xlabel='World x (m)',ylabel='World y (m)',aspect='equal')
        ax.grid(alpha=.15)
        if i<3:
            ax.set(xlim=(bounds[0][0],bounds[1][0]),ylim=(bounds[0][1],bounds[1][1]))
        else:ax.set(xlim=(x[0],x[-1]),ylim=(y[0],y[-1]))
        if i in (1,2):
            key='U' if i==1 else 'union';v=fields[key];r=fields['joint']
            cat=(r<0).astype(int)+2*(v<0).astype(int)
            ax.pcolormesh(x,y,cat.T,cmap=ListedColormap(style.FILLS),vmin=0,vmax=3,shading='nearest',zorder=0)
            for a,c,ls,lw in [(v,style.METHOD,'-',2.3),(r,style.REFERENCE,'--',1.5)]:
                if a.min()<0<a.max():ax.contour(x,y,a.T,[0],colors=[c],linestyles=ls,linewidths=lw,zorder=5)
            s=comparison(v,r,np.ones(v.shape,bool));stats[key]=s
            ax.text(.02,.98,f"Slice miss / extra: {s['miss']} / {s['extra']}\nMax value difference: {s['max_abs']:.2e}",transform=ax.transAxes,va='top',fontsize=9,
                    bbox=dict(facecolor='white',edgecolor='none',alpha=.9),zorder=10)
        if i==3:
            diff=fields['union']-fields['joint'];lim=max(float(np.max(abs(diff))),.01)
            mesh=ax.pcolormesh(x,y,diff.T,cmap='RdBu_r',norm=SymLogNorm(linthresh=.01,vmin=-lim,vmax=lim),shading='nearest')
            fig.colorbar(mesh,ax=ax,fraction=.046,pad=.03,label='W - J_reference (symlog color scale)')
            inside=fields['inside']
            if inside.any() and not inside.all():ax.contour(x,y,inside.T,[.5],colors=['#222222'],linestyles=':',linewidths=1.3)
            ax.text(.02,.98,'Dotted: initial query fallback boundary\nBlue: value below joint reference',transform=ax.transAxes,va='top',fontsize=8,
                    bbox=dict(facecolor='white',edgecolor='none',alpha=.85))
        for b in boxes:ax.add_patch(Polygon(b,facecolor=style.PHYSICAL,edgecolor=style.PHYSICAL,alpha=.85 if i==0 else .2,zorder=2))
        if i==0:
            for r in rects:ax.add_patch(Polygon(r,facecolor=style.METHOD,edgecolor=style.METHOD,alpha=.22,zorder=3))
            gx=np.linspace(bounds[0][0],bounds[1][0],401);gy=np.linspace(bounds[0][1],bounds[1][1],401);X,Y=np.meshgrid(gx,gy)
            world=World([Box(**b) for b in case['boxes']])
            dist=(world.distance(np.column_stack([X.ravel(),Y.ravel()]))-p.footprint_radius).reshape(X.shape)
            ax.contour(gx,gy,dist,[0],colors=[style.CSPACE],linewidths=1.3)
            ax.add_patch(Circle(start[:2],p.footprint_radius,fill=False,color=style.ROBOT,lw=1.4))
            ax.annotate('',xy=start[:2]+1.7*p.footprint_radius*np.array([np.cos(start[2]),np.sin(start[2])]),xytext=start[:2],arrowprops=dict(arrowstyle='-|>',color=style.ROBOT))
        for a,b,_ in case['faces']:ax.plot(*np.array([a,b]).T,color=style.DETECTED,lw=1.8,zorder=6)
        ax.plot(*start[:2],'o',color=style.ROBOT,ms=4,zorder=7)
    handles=[Patch(facecolor=style.PHYSICAL,label='Physical obstacles (context)'),
             Line2D([],[],color=style.CSPACE,label='Physical C-space outline (A)'),
             Line2D([],[],color=style.DETECTED,label='Ideal C-space faces (no detection)'),
             Patch(facecolor=style.METHOD,alpha=.22,label='Placed rectangles (A)'),
             Line2D([],[],color=style.METHOD,lw=2,label='Actual reuse method: zero contour'),
             Line2D([],[],color=style.REFERENCE,ls='--',label='Same-rectangle joint reference: zero'),
             Patch(facecolor=style.FILLS[1],label='Reference negative only (miss)'),
             Patch(facecolor=style.FILLS[2],label='Method negative only (extra)'),
             Patch(facecolor=style.FILLS[3],label='Both negative')]
    fig.legend(handles=handles,loc='lower center',bbox_to_anchor=(.5,.04),ncol=3,fontsize=8.5,frameon=False)
    fig.text(.5,.017,'Only the initializer changed. Reference is numerical, for the same rectangles; it is not physical-obstacle ground truth.',ha='center',fontsize=9)
    fig.savefig(root/(name+'.png'),dpi=170,bbox_inches='tight',pad_inches=.15);plt.close(fig)
    return dict(id=name,native_heading=float(theta[kt]),native_speed_m_s=float(speeds[kv]),slice_statistics=stats)


def aggregate(root):
    ds=[json.loads(p.read_text()) for p in sorted(root.glob('*_A*.json'))]
    if len(ds)!=32:raise ValueError('need all 32 cases')
    groups={}
    for robot in ('burger','qbot_forward'):
        group=[d for d in ds if d['robot']==robot]
        rows=[]
        for k in range(3):
            rows.append(dict(tolerance=group[0]['levels'][k]['tolerance'],
               error=max(d['levels'][k]['comparison']['all']['max_abs'] for d in group),
               roi_error=max(d['levels'][k]['comparison']['roi']['max_abs'] for d in group),
               miss=sum(d['levels'][k]['comparison']['all']['miss'] for d in group),
               extra=sum(d['levels'][k]['comparison']['all']['extra'] for d in group),
               roi_extra=sum(d['levels'][k]['comparison']['roi']['extra'] for d in group),
               max_down_residual=max(d['levels'][k]['reuse']['residual_down'] for d in group),
               max_F_residual=max(d['levels'][k]['reuse']['residual_F'] for d in group)))
        groups[robot]=dict(cases=len(group),levels=rows,
            raw_upper_violation_count=sum(d['initializer']['raw_upper_violation_count'] for d in group),
            raw_positive_obstacle_count=sum(d['initializer']['raw_positive_obstacle_count'] for d in group),
            below_global_min_cases=sum(d['initializer']['ordering']['below_terminal_global_min_count']>0 for d in group),
            below_global_min_samples=sum(d['initializer']['ordering']['below_terminal_global_min_count'] for d in group),
            below_ref_cases=sum(d['initializer']['ordering']['min_U_minus_reference'] < -1e-4 for d in group),
            query_parity=max(d['initializer']['query_parity_max'] for d in group),
            all_down_residual_pass=all(r['reuse']['converged'] for d in group for r in d['levels']),
            final_F_residual_min=min(d['levels'][-1]['reuse']['residual_F'] for d in group),
            continuation_error=max(d['continuation']['comparison']['all']['max_abs'] for d in group),
            continuation_extra=sum(d['continuation']['comparison']['all']['extra'] for d in group))
    write_json(root/'aggregate.json',dict(groups=groups))
    fig,axs=plt.subplots(1,2,figsize=(10,3.8),constrained_layout=True)
    for robot,color,label in [('burger','#239b92','Burger'),('qbot_forward','#d97925','Forward-only QBot')]:
        base=json.loads((root.parent/'theory_validation/summary.json').read_text())['groups'][robot]['levels']
        rows=groups[robot]['levels'];t=[r['tolerance'] for r in rows]
        axs[0].loglog(t,[r['error'] for r in rows],'o-',color=color,label=label+' actual V0')
        axs[0].loglog(t,[r['union_vs_joint']['max_abs'] for r in base],'o--',color=color,label=label+' ideal direct fields')
        axs[1].semilogx(t,[r['extra'] for r in rows],'o-',color=color,label=label)
    for ax in axs:ax.invert_xaxis();ax.grid(alpha=.2);ax.set_xlabel('Stopping tolerance');ax.legend(fontsize=7)
    axs[0].set(title='Full-grid value agreement',ylabel='Max absolute difference from joint reference')
    axs[1].set(title='Actual V0: extra negative state samples',ylabel='Extra count (all grid states)')
    fig.savefig(root/'reuse_refinement.png',dpi=170);plt.close(fig)
    print(json.dumps(groups,indent=2))


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--cases',nargs='*',default=['burger_A09','burger_A15','qbot_forward_A04','qbot_forward_A15'])
    ap.add_argument('--aggregate',action='store_true')
    a=ap.parse_args();root=Path('benchmarks/results/experiment_a/v0_reuse')
    records=[plot_case(root,name) for name in a.cases]
    if records:write_json(root/'figures.json',dict(date='2026-12-23',figures=records))
    if a.aggregate:aggregate(root)


if __name__=='__main__':main()
