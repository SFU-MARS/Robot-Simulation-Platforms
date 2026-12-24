"""A1 atlas: frozen value slices, first-scan geometry, physical-obstacle HJ reference.

The original A1 data are read-only. The added reference uses exact box-distance
terminal samples and the existing first-order full-grid solver, not ODP or an
analytic solution. Detection is a separate t=0 comparison, never an A1 input.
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
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Patch, Polygon
import numpy as np
from numba import set_num_threads

from benchmarks.a_scenarios import axis, load, load_profile, scene
from benchmarks.a_values import full_grid3
from benchmarks.forward_leak import full_grid
from benchmarks.run import options, worker_inputs
from fast_brt import corner
from nav_core.mapping import OccupancyGrid
from nav_core.safety import make_filter

ROOT = Path(__file__).resolve().parents[2]
INK, BLUE, ORANGE, PURPLE, GREEN = '#263b4c', '#087ca7', '#d46a24', '#972d78', '#087f6b'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def vertices(c, hl, hw, beta):
    return np.asarray(c) + np.array([[-hl,-hw],[hl,-hw],[hl,hw],[-hl,hw]]) @ np.array([axis(beta),axis(beta+np.pi/2)])


def detected(case, cfg, p, v):
    spec = scene(case)
    grid = OccupancyGrid(*spec['grid'], p.map.resolution)
    start = np.asarray(case['start'])
    pose = p.sensor_pose(start)
    angles = np.arange(p.sensor.n_rays)*p.sensor.fov/p.sensor.n_rays
    ranges = spec['w'].raycast(pose[:2], angles+pose[2], p.sensor.range)
    assert cfg['noise_std'] == 0, 'This gallery reproduces the frozen zero-noise initial scan.'
    grid.integrate_scan(pose, angles, ranges, p.sensor.range, p.sensor.range_min)
    kind, kw = options(cfg, p.name, 'M4')
    gate = make_filter(p, kind, v, **kw)
    model = gate.scene(start, grid)
    n = gate._n_obstacle_faces
    result = dict(grid=grid, faces=gate.obstacles.faces,
                  rectangles=model.faces.rectangles()[:n],
                  frontier_rectangles=model.faces.rectangles()[n:])
    assert not model.corners
    gate.close()
    return result


def physical_reference(case, p, v, archive, out):
    """Same A1 grid, query states and finite horizon; physical C-space terminal."""
    four = p.model.n_state == 4
    center = np.asarray(case['focus'])/p.units.length
    if four:
        g = corner.WindowGrid4D.around(center,2.45,.05,30,11,.125,1.)
        dt = corner.cfl_dt_4d(g,v.dynamics_params['aMax'],v.dynamics_params['wMax'])
    else:
        g = corner.WindowGrid.around(center,4.2,.1,30)
        dt = corner.cfl_dt(g)
    signature = dict(case=case, shape=list(g.shape), horizon=v.horizon,
        query_xy_m=archive['xy_m'].tolist(), profile_sha256=sha(ROOT/'robots'/(p.name+'.yaml')),
        reference_implementation_sha256=hashlib.sha256(inspect.getsource(physical_reference).encode()).hexdigest(),
        source_sha256={name:sha(ROOT/name) for name in (
            'nav_core/benchmarks/a_values.py',
            'nav_core/benchmarks/forward_leak.py','fast-brt/fast_brt/corner.py',
            'fast-brt/fast_brt/corner_numba.py')})
    stamp = json.dumps(signature,sort_keys=True)
    target = out/(case['id']+'.npz')
    if target.exists():
        with np.load(target) as old:
            if str(old['signature']) == stamp:
                return old['physical'].copy(), json.loads(str(old['metadata']))
    xx, yy = np.meshgrid(*g.axes()[:2], indexing='ij')
    pts = np.column_stack([xx.ravel(),yy.ravel()])*p.units.length
    clearance = (scene(case)['w'].distance(pts)-p.footprint_radius)/p.units.length
    plane = clearance.reshape(xx.shape)
    terminal = np.broadcast_to(plane.reshape(plane.shape+(1,)*(len(g.shape)-2)),g.shape)
    start = time.perf_counter()
    value = full_grid(g,terminal,v.dynamics_params,v.horizon) if four else full_grid3(g,terminal,v.horizon)
    seconds = time.perf_counter()-start
    s = archive['xy_m']/p.units.length
    x,y = np.meshgrid(s,s)
    rot = case['rotation']
    xy = center + x[...,None]*axis(rot)+y[...,None]*axis(rot+np.pi/2)
    z = np.empty((3,*x.shape,p.model.n_state))
    z[...,:2] = xy
    theta = rot+np.pi+np.deg2rad([-15.,0.,15.])
    if four:
        z[...,2] = p.units.speed_to_model(case['start'][3])
        z[...,3] = theta[:,None,None]
    else:
        z[...,2] = theta[:,None,None]
    result = g.interpolate(value,z.reshape(-1,p.model.n_state)).reshape(archive['direct'].shape)
    assert np.isfinite(result).all()
    assert np.all(value <= terminal + 1e-6)
    metadata = dict(grid_shape=list(g.shape), dx_model=list(g.dx), dt_model=float(dt),
        requested_horizon_model=float(v.horizon), steps=int(np.ceil(v.horizon/float(dt)-1e-9)),
        effective_horizon_model=float(dt)*int(np.ceil(v.horizon/float(dt)-1e-9)),
        solve_wall_s=seconds, terminal='min_box signed_distance - footprint_radius',
        includes_room_walls=True, solver='local first-order full-grid LF; not independent ODP')
    np.savez_compressed(target,physical=result,metadata=json.dumps(metadata),signature=stamp)
    return result,metadata


def draw_case(case, p, v, archive, physical, det, target):
    fig, axes = plt.subplots(2,3,figsize=(16,10))
    fig.subplots_adjust(left=.055,right=.98,top=.84,bottom=.13,wspace=.25,hspace=.38)
    start=np.asarray(case['start']); rot=case['rotation']; focus=np.asarray(case['focus'])
    speed=start[3] if len(start)==4 else p.phys['v']
    heading=np.rad2deg(np.arctan2(np.sin(start[2]),np.cos(start[2])))
    slice_angle=np.rad2deg(np.arctan2(np.sin(rot+np.pi),np.cos(rot+np.pi)))
    robot='Burger' if p.name=='burger' else 'forward-only QBot'
    angle_label=f" | angle {case['angle_deg']:.1f} deg" if case['angle_deg'] is not None else ''
    fig.suptitle(f"A1 | {robot} | {case['id'][-3:]} | {case['world']}{angle_label}",
                 x=.055,ha='left',y=.98,fontsize=18,weight='bold',color=INK)
    fig.text(.055,.938,f"Initial state: x={start[0]:.3f} m, y={start[1]:.3f} m, heading={heading:.1f} deg, speed={speed:.3f} m/s;  radius={p.footprint_radius:.3f} m",fontsize=11)
    fig.text(.055,.909,f"BRT slice: heading={slice_angle:.1f} deg (original A1 central heading), speed={speed:.3f} m/s. Direct-reference horizon={v.horizon*p.units.time:g} s; local update is stationary.",fontsize=10)
    fig.text(.055,.883,'Top: world coordinates. Bottom: focus-centered, rotated coordinates; heading may differ from robot start. Numerical references, not analytic ground truth.',fontsize=10,color='#5b6470')

    def local(points):
        return (np.asarray(points)-focus) @ np.array([axis(rot),axis(rot+np.pi/2)]).T

    def boxes(ax, convert=lambda x:x, fill=True):
        for box in scene(case)['w'].boxes:
            points=convert(vertices(box.center,*box.half,box.yaw))
            ax.add_patch(Polygon(points,closed=True,facecolor=INK if fill else 'none',
                                 edgecolor=INK,alpha=.72 if fill else .85,lw=.8,zorder=3))

    def rectangles(ax,rects,color,**kw):
        for c,hl,hw,beta in rects:
            ax.add_patch(Polygon(vertices(np.asarray(c)*p.units.length,hl*p.units.length,hw*p.units.length,beta),
                                 closed=True,facecolor=color,edgecolor=color,alpha=.22,lw=1.,**kw))

    def footprint(ax):
        ax.add_patch(Circle(start[:2],p.footprint_radius,facecolor='none',edgecolor='#d12c3d',lw=1.5,zorder=6))
        ax.plot(*start[:2],'o',color='#d12c3d',ms=4,zorder=7)
        length=max(p.footprint_radius*1.8,speed*.5)
        ax.annotate('',xy=start[:2]+length*axis(start[2]),xytext=start[:2],
                    arrowprops=dict(arrowstyle='-|>',color='#d12c3d',lw=1.8),zorder=7)

    def cspace(ax, limits):
        x=np.linspace(*limits[0],301);y=np.linspace(*limits[1],301)
        xx,yy=np.meshgrid(x,y)
        clear=(scene(case)['w'].distance(np.column_stack([xx.ravel(),yy.ravel()]))-p.footprint_radius).reshape(xx.shape)
        if clear.min()<0<clear.max():
            ax.contour(x,y,clear,levels=[0],colors=[PURPLE],linewidths=1.2,zorder=4)

    def setup(ax,title,limits):
        ax.set_title(title,loc='left',fontsize=11,weight='bold',pad=10)
        ax.set(xlim=limits[0],ylim=limits[1],aspect='equal',xlabel='x (m)',ylabel='y (m)')
        ax.tick_params(labelsize=8)
        ax.set_facecolor('#f3f6f8')

    h=case['room_half']; full=((-h,h),(-h,h))
    geom=np.vstack([vertices(b['center'],*b['half'],b['yaw']) for b in case['boxes']])
    facearr=np.asarray(case['faces']); allpoints=np.vstack([geom,facearr[:,:2,:].reshape(-1,2)])
    lo=allpoints.min(0)-p.footprint_radius*1.4;hi=allpoints.max(0)+p.footprint_radius*1.4
    mid=(lo+hi)/2; span=max(hi-lo); zoom=((mid[0]-span/2,mid[0]+span/2),(mid[1]-span/2,mid[1]+span/2))
    a,b,n=facearr.transpose(1,0,2)
    ideal=v.place(a/p.units.length,b/p.units.length,n)
    ax=axes[0,0];setup(ax,'A  Physical scene and initial robot state',full)
    boxes(ax);cspace(ax,full);footprint(ax)
    ax.plot(*case['goal'],'*',ms=12,color=GREEN,zorder=7)
    extent=float(archive['xy_m'][-1])
    region=focus+np.array([[-extent,-extent],[extent,-extent],[extent,extent],[-extent,extent]])@np.array([axis(rot),axis(rot+np.pi/2)])
    ax.add_patch(Polygon(region,fill=False,edgecolor='black',lw=1.4,ls='--',zorder=8))
    ax.text(.03,.03,'Dashed box: BRT slice ROI\nArrow: initial velocity direction',transform=ax.transAxes,fontsize=8,
            bbox=dict(facecolor='white',alpha=.9,edgecolor='none'),zorder=9)
    ax=axes[0,1];setup(ax,'B  Ideal C-space faces / placed rectangles',zoom)
    boxes(ax);rectangles(ax,ideal.rectangles(),BLUE,zorder=2);cspace(ax,zoom)
    for pa,pb,_ in case['faces']: ax.plot(*np.array([pa,pb]).T,color=BLUE,lw=2.4,zorder=5)
    ax=axes[0,2];setup(ax,f"C  Initial scan: {len(det['faces'])} detected obstacle faces",full)
    grid=det['grid']; ax.imshow(grid.state(),origin='lower',extent=[grid.origin[0],grid.origin[0]+grid.nx*grid.res,
        grid.origin[1],grid.origin[1]+grid.ny*grid.res],cmap=ListedColormap(['#d8dce2','#ffffff','#777f87']),vmin=0,vmax=2,interpolation='nearest')
    boxes(ax,fill=False);rectangles(ax,det['rectangles'],ORANGE,zorder=2)
    for c,hl,hw,beta in det['frontier_rectangles']:
        pts=vertices(np.asarray(c)*p.units.length,hl*p.units.length,hw*p.units.length,beta)
        ax.add_patch(Polygon(pts,fill=False,edgecolor='#8592a1',ls=':',lw=.7,zorder=2))
    cspace(ax,full)
    for f in det['faces']: ax.plot(*np.array([f.a,f.b]).T,color=ORANGE,lw=1.8,zorder=5)
    footprint(ax)
    ax.text(.03,.03,'Detected faces / rectangles (orange)\nUnknown (gray); frontiers (dotted)\nNot used in panels D-F',transform=ax.transAxes,fontsize=8,
            bbox=dict(facecolor='white',alpha=.9,edgecolor='none'),zorder=9)

    s=archive['xy_m'];mask=archive['mask'];ref=archive['direct'][1];phys=physical[1]
    for ax,key,title in zip(axes[1],('primitive','repair','physical'),
            ('D  Primitive union (ideal faces)','E  Local update (ideal faces)','F  Physical-obstacle numerical BRT')):
        vals=phys if key=='physical' else archive[key][1]
        ax.contourf(s,s,(vals<0).astype(int),levels=[-.5,.5,1.5],colors=['#eef7f4','#edb18d'],zorder=0)
        if key!='physical':
            ax.contourf(s,s,np.where(mask,np.nan,1.),levels=[.5,1.5],colors=['#82c9df'],alpha=.65,zorder=1)
        boxes(ax,convert=local)
        for field,color,style in ((ref,PURPLE,'--'),(phys,'black','-')):
            if field.min()<0<field.max(): ax.contour(s,s,field,levels=[0],colors=[color],linestyles=style,linewidths=1.5,zorder=5)
        setup(ax,title,((s[0],s[-1]),(s[0],s[-1])))
        ax.set_xlabel('local x (m)');ax.set_ylabel('local y (m)')
        direction=axis(np.pi)*extent*.26
        ax.annotate('',xy=(s[-1]*.8+direction[0],s[-1]*.8+direction[1]),xytext=(s[-1]*.8,s[-1]*.8),
                    arrowprops=dict(arrowstyle='-|>',color=INK,lw=1.4),zorder=8)
        if key=='physical' and (np.all(phys<0) or np.all(phys>=0)):
            label='Negative throughout this ROI' if np.all(phys<0) else 'Nonnegative throughout this ROI'
            ax.text(.03,.03,label+'\nNo zero contour inside the panel',transform=ax.transAxes,fontsize=8,
                    bbox=dict(facecolor='white',alpha=.9,edgecolor='none'),zorder=9)
    fig.legend(handles=[Patch(color=INK,label='Physical obstacle'),Line2D([],[],color=PURPLE,label='True footprint-offset boundary (top)'),
        Line2D([],[],color=BLUE,lw=2,label='Ideal C-space face'),Patch(facecolor=BLUE,alpha=.25,label='Placed rectangle (ideal)'),
        Patch(facecolor='#edb18d',label='Negative value (panel field)'),
        Line2D([],[],color=PURPLE,ls='--',label='Direct HJ: placed rectangles'),
        Line2D([],[],color='black',label='Direct HJ: physical obstacles')],
        loc='lower center',bbox_to_anchor=(.5,.015),ncol=4,frameon=False,fontsize=9)
    fig.savefig(target,dpi=155)
    plt.close(fig)


def evaluate(task):
    case,cfg,source,out,figures=task
    set_num_threads(1)
    p,_,v=worker_inputs(case['robot'],load_profile(case['robot']).sensor.range)
    with np.load(source/'values'/(case['id']+'.npz')) as f: archive={k:f[k].copy() for k in f.files}
    physical,meta=physical_reference(case,p,v,archive,out)
    det=detected(case,cfg,p,v)
    draw_case(case,p,v,archive,physical,det,figures/(case['id']+'.png'))
    meta.update(id=case['id'],robot=case['robot'],start=case['start'],
        detected_obstacle_faces=len(det['faces']),frontier_rectangles=len(det['frontier_rectangles']),
        original_data_sha256=sha(source/'values'/(case['id']+'.npz')),
        v0_sha256=sha(ROOT/p.base_value),
        physical_middle_slice_negative=int((physical[1]<0).sum()),slice_positions=int(physical[1].size),
        slice_headings_rad=(case['rotation']+np.pi+np.deg2rad([-15.,0.,15.])).tolist())
    return meta


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--source',type=Path,default=Path('outputs/experiment_a'))
    ap.add_argument('--out',type=Path,default=Path('outputs/experiment_a1_gallery'))
    ap.add_argument('--figures',type=Path,default=Path('../docs/figures/a1_gallery'))
    ap.add_argument('--cases',nargs='*')
    ap.add_argument('--workers',type=int,default=2)
    args=ap.parse_args()
    args.out.mkdir(parents=True,exist_ok=True);args.figures.mkdir(parents=True,exist_ok=True)
    data=load();cases=[c for c in data['cases'] if not args.cases or c['id'] in args.cases]
    if args.cases and len(cases)!=len(set(args.cases)):ap.error('unknown case ID')
    records=[]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        jobs=[pool.submit(evaluate,(c,data['study'],args.source,args.out,args.figures)) for c in cases]
        for job in as_completed(jobs):
            r=job.result();records.append(r)
            print(r['id'],'physical solve',round(r['solve_wall_s'],2),'s; faces',r['detected_obstacle_faces'],flush=True)
            (args.out/'manifest.json').write_text(json.dumps(sorted(records,key=lambda x:x['id']),indent=2)+'\n')


if __name__=='__main__':main()
