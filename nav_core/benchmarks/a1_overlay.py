"""Four-panel A1 atlas on frozen initial detection snapshots.

Recomputes before/after fields from identical detected geometry and the actual
initial heading. Does not reuse or overwrite the ideal-geometry A1 arrays.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import hashlib
import inspect
import json
from pathlib import Path
import time

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.colors import ListedColormap, BoundaryNorm
from matplotlib.patches import Circle, Patch, Polygon, Rectangle
import numpy as np
from numba import set_num_threads

from benchmarks.a1_gallery import detected, vertices, sha, ROOT
from benchmarks.a_scenarios import axis, load, scene, load_profile
from benchmarks.a_values import full_grid3
from benchmarks.forward_leak import full_grid
from benchmarks.run import options, worker_inputs
from fast_brt import corner
from nav_core.mapping import boundary_edges
from nav_core.safety import make_filter

from benchmarks.a1_plot_style import PHYSICAL, CSPACE, DETECTED, METHOD, REFERENCE, FRONTIER, FILLS


def compute(out,case_id='burger_A01'):
    data=load()
    case=next(c for c in data['cases'] if c['id']==case_id)
    cfg=data['study']
    p,_,v=worker_inputs(case['robot'],load_profile(case['robot']).sensor.range)
    det=detected(case,cfg,p,v)
    start=np.asarray(case['start'])
    four=p.model.n_state==4
    speed=float(start[3]) if four else p.phys['v']
    horizon_s=v.horizon*p.units.time
    points=np.vstack([vertices(b['center'],*b['half'],b['yaw']) for b in case['boxes']])
    # Show the whole target object, its inflated boundary and the forward BRT
    # front, plus the initial footprint. Exclude distant room walls from sizing.
    # Display sizing is a heuristic, not a reachable-set bound. For the 4D
    # car use distance while braking to the speed floor, keeping geometry
    # legible; the actual PDE domain still gets the full vMax*T padding.
    if four:
        brake_time=min(horizon_s,(speed-p.phys['v_min'])/p.phys['a_max'])
        display_travel=speed*brake_time-.5*p.phys['a_max']*brake_time**2+p.phys['v_min']*(horizon_s-brake_time)
    else:
        display_travel=speed*horizon_s
    padding=p.footprint_radius+display_travel+.04
    lo=np.minimum(points.min(0)-padding,start[:2]-p.footprint_radius-.04)
    hi=np.maximum(points.max(0)+padding,start[:2]+p.footprint_radius+.04)
    center=(lo+hi)/2
    half=max(hi-lo)/2
    lo=center-half;hi=center+half
    xs=np.linspace(lo[0],hi[0],301);ys=np.linspace(lo[1],hi[1],301)
    xx,yy=np.meshgrid(xs,ys)
    xy=np.column_stack([xx.ravel(),yy.ravel()])
    states=np.column_stack([xy/p.units.length,np.full(xx.size,start[2])])
    if four:states=np.column_stack([states,np.full(xx.size,p.units.speed_to_model(speed))])
    fields=[];models=[];gates=[]
    for method in ('M4','M5'):
        kind,kw=options(cfg,p.name,method)
        if method=='M5':kw.update(corner_mode='sync',corner_delay='measured')
        gate=make_filter(p,kind,v,**kw)
        model=gate.scene(start,det['grid'])
        model.primitive_extension=kw.get('primitive_extension',False)
        model.window_extension=kw.get('window_extension',False)
        fields.append(model.hj_margin(states).reshape(xx.shape))
        models.append(model);gates.append(gate)
    for key in ('center','beta','length','half_len','half_wid','collapse','shift'):
        np.testing.assert_array_equal(getattr(models[0].faces,key),getattr(models[1].faces,key))
    before,after=fields
    assert np.isfinite(before).all() and np.isfinite(after).all()
    assert np.all(after<=before+1e-10)
    # Add travel padding beyond the visualization domain, not outside-domain
    # extrapolation of the old 28 cm crop. This is not a domain-error certificate.
    domain_half=half/p.units.length+v.reach+.2
    if four:
        par=v.dynamics_params
        g=corner.WindowGrid4D.around(center/p.units.length,domain_half,.05,30,11,par['vMin'],par['vMax'])
        dt=float(corner.cfl_dt_4d(g,par['aMax'],par['wMax']))
    else:
        g=corner.WindowGrid.around(center/p.units.length,domain_half,.1,30)
        dt=float(corner.cfl_dt(g))
    gx,gy=np.meshgrid(*g.axes()[:2],indexing='ij')
    world=scene(case)['w']
    plane=((world.distance(np.column_stack([gx.ravel(),gy.ravel()])*p.units.length)-p.footprint_radius)/p.units.length).reshape(gx.shape)
    terminal=np.broadcast_to(plane.reshape(plane.shape+(1,)*(len(g.shape)-2)),g.shape)
    begun=time.perf_counter()
    full=full_grid(g,terminal,v.dynamics_params,v.horizon) if four else full_grid3(g,terminal,v.horizon)
    ref=g.interpolate(full,models[0]._v0_states(states)).reshape(xx.shape)
    reference_seconds=time.perf_counter()-begun
    assert np.isfinite(ref).all() and ref.min()<0<ref.max()
    assert np.all(full<=terminal+1e-6)
    true_clear=(world.distance(xy)-p.footprint_radius).reshape(xx.shape)
    fronts=[np.array([e.a,e.b]).tolist() for e in boundary_edges(det['grid'],footprint_radius=p.footprint_radius) if e.kind=='frontier']
    rects=[np.r_[np.asarray(c)*p.units.length,hl*p.units.length,hw*p.units.length,beta].tolist()
           for c,hl,hw,beta in det['rectangles']]
    steps=int(np.ceil(v.horizon/dt-1e-9))
    metadata=dict(case=case,units=dict(length=p.units.length,time=p.units.time),
        footprint_radius=p.footprint_radius,speed=speed,scan_time_s=0.,
        computation_sha256=hashlib.sha256(inspect.getsource(compute).encode()).hexdigest(),
        display=dict(x_limits=[float(xs[0]),float(xs[-1])],y_limits=[float(ys[0]),float(ys[-1])],
                     grid=[len(ys),len(xs)],travel_heuristic_m=float(display_travel)),
        detected_faces=[np.array([f.a,f.b]).tolist() for f in det['faces']],
        rectangle_approximation=rects,frontiers=fronts,unknown='occupied',
        detector=dict(face_tol_cells=1.5,short_face_support=True,placement='inward'),
        initial_heading_used=True,primitive_extension=True,window_extension=True,
        reference=dict(grid=list(g.shape),spacing_m=float(g.dx[0])*p.units.length,dt_model=dt,
                       steps=steps,horizon_s=steps*dt*p.units.time,requested_horizon_s=v.horizon*p.units.time,
                       wall_s=reference_seconds,includes_room_walls=True,
                       solver='first-order full-grid LF',terminal='physical box distance minus circular footprint radius'),
        local_update=dict(mode='synchronous frozen-snapshot diagnostic',windows=len(models[1].corners),
            queue_empty=[bool(w.stats.converged) for w in models[1].corners],
            point_updates=sum(w.stats.point_updates for w in models[1].corners),
            decreased_samples=int((after<before-1e-10).sum()),
            nonnegative_to_negative=int(((before>=0)&(after<0)).sum())),
        input_sha256={name:sha(ROOT/name) for name in ('robots/'+p.name+'.yaml',p.base_value,
            'nav_core/benchmarks/scenarios/experiment_a.json','nav_core/nav_core/safety/scene.py',
            'nav_core/nav_core/mapping/obstacles.py','nav_core/nav_core/mapping/occupancy.py',
            'nav_core/benchmarks/a_values.py','nav_core/benchmarks/forward_leak.py',
            'fast-brt/fast_brt/corner.py','fast-brt/fast_brt/corner_numba.py')})
    out.parent.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(out,xs=xs,ys=ys,before=before,after=after,reference=ref,
                        true_clearance=true_clear,metadata=json.dumps(metadata))
    for gate in gates:gate.close()
    return metadata


def render(path,dest,paper=False):
    with np.load(path) as a:
        xs,ys=a['xs'],a['ys'];fields=[a['before'],a['after']];ref=a['reference'];clear=a['true_clearance']
        meta=json.loads(str(a['metadata']))
    case=meta['case'];start=np.asarray(case['start']);radius=meta['footprint_radius']
    limits=((xs[0],xs[-1]),(ys[0],ys[-1]))
    fig,axs=plt.subplots(2,2,figsize=(13.5,12.6))
    fig.subplots_adjust(left=.065,right=.975,top=.885,bottom=.185,wspace=.18,hspace=.27)
    robot_name='Burger' if case['robot']=='burger' else 'forward-only QBot'
    fig.suptitle(f"{robot_name} {case['id'][-3:]}  |  Initial detection and BRT comparison",x=.065,ha='left',y=.98,
                 fontsize=19,weight='bold',color='#243747')
    deg=np.rad2deg(start[2])
    fig.text(.065,.944,f'Initial state: ({start[0]:.3f}, {start[1]:.3f}) m   |   heading {deg:.1f} deg   |   speed {meta["speed"]:.2f} m/s   |   footprint radius {radius:.3f} m',fontsize=11)
    fig.text(.065,.918,'All axes: world coordinates. B, C and D share the same Detail view. Both BRT slices use the initial heading and speed.',fontsize=10,color='#53636f')

    def setup(ax,title,lim):
        ax.set_title(title,loc='left',fontsize=12,weight='bold',pad=10,color='#243747')
        ax.set(xlim=lim[0],ylim=lim[1],aspect='equal',xlabel='world x (m)',ylabel='world y (m)')
        ax.tick_params(labelsize=9)
        for sp in ax.spines.values():sp.set_color('#bbc6ce')

    def physical(ax):
        for b in scene(case)['w'].boxes:
            ax.add_patch(Polygon(vertices(b.center,*b.half,b.yaw),facecolor=PHYSICAL,edgecolor=PHYSICAL,
                                 lw=.6,alpha=.95,zorder=5))

    def robot(ax):
        ax.add_patch(Circle(start[:2],radius,fill=False,edgecolor='#b7313c',lw=1.6,zorder=10))
        ax.plot(*start[:2],'o',ms=3.5,color='#b7313c',zorder=11)
        ax.annotate('',xy=start[:2]+radius*1.7*axis(start[2]),xytext=start[:2],
                    arrowprops=dict(arrowstyle='-|>',color='#b7313c',lw=1.8),zorder=10)

    def observed(ax,rectangles=False):
        for pts in meta['frontiers']:
            ax.plot(*np.array(pts).T,color=FRONTIER,ls=':',lw=1.05,zorder=6)
        if rectangles:
            for cx,cy,hl,hw,beta in meta['rectangle_approximation']:
                ax.add_patch(Polygon(vertices([cx,cy],hl,hw,beta),facecolor=DETECTED,
                                     edgecolor=DETECTED,alpha=.18,lw=.6,zorder=3))
        for pts in meta['detected_faces']:
            ax.plot(*np.array(pts).T,color=DETECTED,lw=1.8 if rectangles else 1.1,zorder=7)

    h=case['room_half'];ax=axs[0,0]
    setup(ax,'A  Physical scene and initial robot state',((-h,h),(-h,h)))
    physical(ax);robot(ax)
    ax.plot(*case['goal'],'*',ms=13,color='#12846a',zorder=8)
    ax.annotate('Goal',case['goal'],xytext=(9,-5),textcoords='offset points',fontsize=9,color='#12846a')
    ax.add_patch(Rectangle((xs[0],ys[0]),xs[-1]-xs[0],ys[-1]-ys[0],fill=False,ls='--',edgecolor='#444',lw=1.3,zorder=9))
    ax.text(xs[0],ys[-1]+.06,'Detail view (B-D)',fontsize=9,color='#333')

    ax=axs[0,1];setup(ax,'B  C-space geometry: true vs detected',limits)
    observed(ax,rectangles=True);physical(ax)
    ax.contour(xs,ys,clear,levels=[0],colors=[CSPACE],linewidths=1.8,zorder=8)
    # Redraw detected lines over the true line when they coincide.
    for pts in meta['detected_faces']:ax.plot(*np.array(pts).T,color=DETECTED,lw=1.8,zorder=9)
    robot(ax)

    for ax,field,title in zip(axs[1],fields,('C  Primitive-union BRT','D  Local-update BRT')):
        setup(ax,title,limits)
        classes=(ref<=0).astype(int)+2*(field<=0).astype(int)
        # Class IDs are categorical: interpolation can create false blue bands
        # between class 0 and class 2. Keep the historical <= 0 convention here.
        ax.pcolormesh(xs,ys,classes,cmap=ListedColormap(FILLS),
                      norm=BoundaryNorm([-.5,.5,1.5,2.5,3.5],4),shading='nearest',zorder=0)
        physical(ax);observed(ax)
        if field.min()<0<field.max():
            ax.contour(xs,ys,field,levels=[0],colors=[METHOD],linewidths=2.,zorder=8)
        ax.contour(xs,ys,ref,levels=[0],colors=[REFERENCE],linestyles='--',linewidths=1.8,zorder=9)
        robot(ax)

    duration=meta['reference']['requested_horizon_s']
    fig.text(.065,.137,f'Reference: physical obstacles + circular footprint; numerical full-grid HJ, T = {duration:g} s. Dashed boundary is identical in C and D.',fontsize=9.5,color='#42515d')
    fig.text(.065,.115,'Method: one initial scan, unknown = occupied; local update shown after synchronous completion (stationary target). No online timing claim.',fontsize=9.5,color='#42515d')
    handles=[Patch(facecolor=PHYSICAL,label='Physical obstacles'),Line2D([],[],color=CSPACE,lw=1.8,label='C-space obstacle boundary'),
        Line2D([],[],color=DETECTED,lw=1.8,label='Detected C-space obstacle boundary'),
        Patch(facecolor=DETECTED,alpha=.18,label='Rectangle approximation'),
        Line2D([],[],color=FRONTIER,ls=':',label='Unknown-space boundary'),
        Line2D([],[],color=REFERENCE,ls='--',lw=1.8,label='Physical reference BRT boundary'),
        Line2D([],[],color=METHOD,lw=2,label='Computed BRT boundary'),
        Patch(facecolor=FILLS[1],label='Reference BRT only'),
        Patch(facecolor=FILLS[2],label='Computed BRT only'),
        Patch(facecolor=FILLS[3],label='Overlap of both BRTs')]
    fig.legend(handles=handles,loc='lower center',bbox_to_anchor=(.5,.012),ncol=3,frameon=False,fontsize=9)
    if paper:
        # Paper-width export of the same arrays; computation and gallery layout
        # stay unchanged. Put detailed provenance in the LaTeX caption.
        fig.set_size_inches(7.1,7.3)
        fig.subplots_adjust(left=.085,right=.98,top=.89,bottom=.235,wspace=.27,hspace=.40)
        for artist in list(fig.texts)+list(fig.legends):
            artist.remove()
        fig.text(.085,.974,f"{robot_name} {case['id'][-3:]} | Initial detection and BRT comparison",
                 fontsize=11,weight='bold',color='#243747')
        fig.text(.085,.945,f"Initial position ({start[0]:.3f}, {start[1]:.3f}) m; heading {deg:.1f} deg; "
                 f"speed {meta['speed']:.2f} m/s",fontsize=8)
        fig.text(.085,.923,f"Footprint radius {radius:.3f} m. B-D: same world-coordinate Detail view.",fontsize=8)
        titles=['A  Physical scene','B  True vs detected C-space','C  Primitive-union BRT','D  Local-update BRT']
        for ax,title in zip(axs.flat,titles):
            ax.set_title(title,loc='left',fontsize=9,pad=8,weight='bold')
            ax.xaxis.label.set_size(8);ax.yaxis.label.set_size(8)
            ax.tick_params(labelsize=7)
            for label in ax.texts:label.set_fontsize(7)
        fig.legend(handles=handles,loc='lower center',bbox_to_anchor=(.53,.015),
                   ncol=2,frameon=False,fontsize=7.5,columnspacing=1.2)
    dest.parent.mkdir(parents=True,exist_ok=True)
    fig.savefig(dest,dpi=180)
    if not paper:
        fig.savefig(dest.with_suffix('.svg'))
    plt.close(fig)
    return meta


def run_case(task):
    case_id,data_dir,figure_dir,reuse,render_only=task
    set_num_threads(1)
    path=data_dir/(case_id+'.npz')
    valid=False
    if reuse and path.exists():
        with np.load(path) as a:meta=json.loads(str(a['metadata']))
        valid=(meta['case']['id']==case_id and
               meta.get('computation_sha256')==hashlib.sha256(inspect.getsource(compute).encode()).hexdigest() and
               all(sha(ROOT/n)==digest for n,digest in meta['input_sha256'].items()))
    if not render_only and not valid:compute(path,case_id)
    meta=render(path,figure_dir/(case_id+'.png'))
    path.with_suffix('.json').write_text(json.dumps(meta,indent=2)+'\n')
    return meta


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--data',type=Path,default=Path('outputs/experiment_a1_overlay/burger_A01.npz'))
    ap.add_argument('--figure',type=Path,default=Path('../docs/figures/a1_overlay/burger_A01.png'))
    ap.add_argument('--render-only',action='store_true')
    ap.add_argument('--all',action='store_true',help='Generate every frozen case using the output directories of --data and --figure')
    ap.add_argument('--cases',nargs='+',help='Generate selected frozen case IDs')
    ap.add_argument('--workers',type=int,default=2)
    ap.add_argument('--reuse',action='store_true',help='Reuse fields only when computation and input hashes match')
    args=ap.parse_args();set_num_threads(1)
    if args.all or args.cases:
        data=load();ids=[c['id'] for c in data['cases'] if args.all or c['id'] in args.cases]
        if args.cases and not args.all and set(ids)!=set(args.cases):ap.error('Unknown case ID')
        records=[]
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            jobs=[pool.submit(run_case,(i,args.data.parent,args.figure.parent,args.reuse,args.render_only)) for i in ids]
            for job in as_completed(jobs):
                meta=job.result();records.append(meta)
                print(meta['case']['id'],'windows',meta['local_update']['windows'],
                      'reference',round(meta['reference']['wall_s'],2),'s',flush=True)
                (args.data.parent/'manifest.json').write_text(json.dumps(sorted(records,key=lambda x:x['case']['id']),indent=2)+'\n')
        return
    if not args.render_only:compute(args.data)
    meta=render(args.data,args.figure)
    args.data.with_suffix('.json').write_text(json.dumps(meta,indent=2)+'\n')
    print(json.dumps({'figure':str(args.figure),'reference':meta['reference'],'local_update':meta['local_update']},indent=2))


if __name__=='__main__':main()
