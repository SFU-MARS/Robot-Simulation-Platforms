"""Burger A15 +0.2 m observation: grid sensitivity and a straight-ray witness."""
import json,time
from pathlib import Path
from dataclasses import asdict
import numpy as np
from numba import set_num_threads
from benchmarks.a_scenarios import load,load_profile,scene,axis
from benchmarks.a1_gallery import detected
from benchmarks.run import options,worker_inputs
from nav_core.safety import make_filter,Scene


def ray_intersections(origin,direction,rects,scale):
    hits=[]
    for index,(c,hl,hw,beta) in enumerate(rects):
        origin_local=(origin/scale-c)@np.array([axis(beta),axis(beta+np.pi/2)]).T
        rate=direction@np.array([axis(beta),axis(beta+np.pi/2)]).T/scale
        lo,hi=0.,np.inf
        for k,h in enumerate([hl,hw]):
            if abs(rate[k])<1e-12:
                if abs(origin_local[k])>h:lo,hi=1.,0.
            else:
                a,b=sorted([(-h-origin_local[k])/rate[k],(h-origin_local[k])/rate[k]])
                lo=max(lo,a);hi=min(hi,b)
        if lo<=hi:hits.append(dict(rectangle=index,distance_interval_m=[float(lo),float(hi)]))
    return hits


def main():
    set_num_threads(1);D=load();c=next(c for c in D['cases'] if c['id']=='burger_A15');p,_,v=worker_inputs(c['robot'],load_profile(c['robot']).sensor.range)
    det=detected(c,D['study'],p,v);state=np.array(c['start']);state[:2]+=.2*axis(state[2]);world=scene(c)['w'];pose=p.sensor_pose(state);angles=np.arange(p.sensor.n_rays)*p.sensor.fov/p.sensor.n_rays
    det['grid'].integrate_scan(pose,angles,world.raycast(pose[:2],angles+pose[2],p.sensor.range),p.sensor.range,p.sensor.range_min)
    s=np.linspace(-.75,.65,1401);r=np.linspace(-.0469,.0469,101);ss,rr=np.meshgrid(s,r);t=axis(c['rotation']+np.pi);n=axis(c['rotation']+np.pi/2);xy=ss[...,None]*t+rr[...,None]*n
    z=np.column_stack([xy.reshape(-1,2)/p.units.length,np.full(ss.size,c['start'][2])]);records=[];fields={};frames=None
    for name,theta,dx in [('baseline',30,.1),('theta60',60,.1),('theta120',120,.1),('xy_half',30,.05),('theta120_xy_half',120,.05)]:
        kind,kw=options(D['study'],p.name,'M5');kw.update(corner_mode='sync',corner_delay='measured',corner_theta=theta,corner_dx=dx)
        gate=make_filter(p,kind,v,**kw);begun=time.perf_counter();model=gate.scene(state,det['grid']);model.primitive_extension=model.window_extension=True
        all_field=model.hj_margin(z).reshape(ss.shape)*p.units.length
        count=gate._n_obstacle_faces;faces=type(model.faces)(*(getattr(model.faces,k)[:count] for k in ('center','beta','length','half_len','half_wid','collapse','shift')))
        if frames is None:frames=faces.rectangles()
        obs=Scene(v,faces,None,gate.clearance,gate.horizon,corners=model.corners);obs.primitive_extension=obs.window_extension=True
        field=obs.hj_margin(z).reshape(ss.shape)*p.units.length;fields[name]=field;fields[name+'_frontier']=all_field
        closed=np.flatnonzero(np.max(field,axis=0)<=0);probe=np.argmin(abs(s+.45))
        rec=dict(variant=name,theta_nodes=theta,dx_m=dx*p.units.length,windows=len(model.corners),window_stats=[asdict(w.stats) for w in model.corners],closed_cross_sections=int(len(closed)),closed_s_range=[float(s[closed[0]]),float(s[closed[-1]])] if len(closed) else None,center_margin_at_s_minus045_m=float(field[50,probe]),wall_s=time.perf_counter()-begun)
        records.append(rec);print(name,rec['closed_s_range'],rec['center_margin_at_s_minus045_m'],round(rec['wall_s'],2),flush=True);gate.close()
    origin=-.45*t;direction=axis(state[2]);hits=ray_intersections(origin,direction,frames,p.units.length)
    end_distance=1.1;path=origin+np.linspace(0,end_distance,11001)[:,None]*direction
    minimum=float((world.distance(path)-p.footprint_radius).min())
    radius=p.phys['v']/p.phys['w_max'];center=path[-1]+radius*axis(state[2]+np.pi/2)
    phases=state[2]+np.linspace(0,2*np.pi,10001)
    circle=center+radius*np.column_stack([np.sin(phases),-np.cos(phases)])
    circle_min=float((world.distance(circle)-p.footprint_radius).min())
    # Distance to obstacles is 1-Lipschitz. Subtract half the arc/line sample spacing.
    lower_bound=min(minimum-end_distance/11000/2,circle_min-radius*2*np.pi/10000/2)
    result=dict(case=c['id'],snapshot_advance_m=.2,primitive_grid=[int(n) for n in v.n],variants=records,witness=dict(start_xy_m=origin.tolist(),heading_rad=float(state[2]),control_w=0.,fitted_rectangle_ray_intersections=hits,physical_checked_length_m=end_distance,physical_sampled_min_clearance_m=minimum,loiter_control_w=p.phys['w_max'],loiter_radius_m=radius,loiter_sampled_min_clearance_m=circle_min,continuous_straight_then_loiter_clearance_lower_bound_m=lower_bound),scope='Obstacle-only field isolates local solve. Fixed initial heading, same accumulated scan geometry. Refinements retain default tol/sweep cap, so these are sensitivity diagnostics, not certified convergence.')
    out=Path('outputs/experiment_a1_audit');np.savez_compressed(out/'burger_A15_resolution.npz',s=s,r=r,**fields,metadata=json.dumps(result))
    Path('benchmarks/results/experiment_a/a15_resolution.json').write_text(json.dumps(result,indent=2)+'\n')
    plot()


def plot():
    """Render saved fields and the analytic control witness without solving again."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Circle
    from benchmarks.a1_gallery import vertices
    c=next(c for c in load()['cases'] if c['id']=='burger_A15')
    result=json.loads(Path('benchmarks/results/experiment_a/a15_resolution.json').read_text())
    w=result['witness'];theta=w['heading_rad'];start=np.array(w['start_xy_m'])
    end=start+1.1*axis(theta);center=end+.1*axis(theta+np.pi/2)
    phi=theta+np.linspace(0,2*np.pi,1001);circle=center+.1*np.column_stack([np.sin(phi),-np.cos(phi)])
    fig,axs=plt.subplots(1,2,figsize=(12,5.7));fig.subplots_adjust(left=.07,right=.98,top=.82,bottom=.19,wspace=.28)
    fig.suptitle('Burger A15 | A feasible witness and local-grid sensitivity',x=.07,ha='left',y=.97,fontsize=16,weight='bold')
    fig.text(.07,.90,'Frozen geometry after the +0.20 m scan. Obstacle-only local field; frontier contribution removed.',fontsize=10)
    ax=axs[0];ax.set_title('A  Physically feasible straight + loiter control',loc='left',fontsize=10)
    for b in c['boxes']:ax.add_patch(Polygon(vertices(b['center'],*b['half'],b['yaw']),fc='#45515c'))
    xs=np.linspace(-.7,.9,401);ys=np.linspace(-.55,.65,301);xx,yy=np.meshgrid(xs,ys)
    clear=(scene(c)['w'].distance(np.column_stack([xx.ravel(),yy.ravel()]))-.124).reshape(xx.shape)
    ax.contour(xs,ys,clear,[0],colors=['#1672a4'],linewidths=1.3)
    ax.plot(*np.array([start,end]).T,c='#16856a',lw=2,label='Straight: omega = 0')
    ax.plot(*circle.T,c='#bf8b22',lw=2,label='Loiter: omega = 1 rad/s')
    ax.add_patch(Circle(start,.124,fill=False,color='#bd3542',lw=1));ax.plot(*start,'o',c='#bd3542',ms=4)
    ax.annotate('M5 < 0 at this state',start,xytext=(-.62,-.45),arrowprops=dict(arrowstyle='->',color='#bd3542'),fontsize=9)
    ax.set(xlim=(-.7,.9),ylim=(-.55,.65),aspect='equal',xlabel='world x (m)',ylabel='world y (m)');ax.legend(fontsize=8,loc='upper left')
    ax=axs[1];ax.set_title('B  M5 margin along the corridor centerline',loc='left',fontsize=10)
    with np.load('outputs/experiment_a1_audit/burger_A15_resolution.npz') as a:
        for key,color,label in [('baseline','#8d329e','1 cm, 30 headings'),('theta120','#bf8b22','1 cm, 120 headings'),('xy_half','#1672a4','0.5 cm, 30 headings'),('theta120_xy_half','#16856a','0.5 cm, 120 headings')]:
            ax.plot(a['s'],a[key][50],color=color,label=label)
    ax.axhline(0,color='#777',lw=.8);ax.axvline(-.45,color='#aaa',ls=':',lw=1)
    ax.set(xlim=(-.7,.3),ylim=(-.004,.015),xlabel='longitudinal coordinate s (m)',ylabel='HJ margin scaled to m');ax.legend(fontsize=8,loc='upper left')
    fig.text(.07,.07,'Witness continuous physical-clearance lower bound: 3.26 cm (complete scene, including room walls).',fontsize=10)
    fig.text(.07,.025,'Grid refinements are sensitivity tests; positive sampled margins do not certify the entire numerical field.',fontsize=9)
    dest=Path('../docs/figures/a1_audit/burger_A15_resolution')
    fig.savefig(dest.with_suffix('.png'),dpi=180);fig.savefig(dest.with_suffix('.svg'));plt.close(fig)

if __name__=='__main__':main()
