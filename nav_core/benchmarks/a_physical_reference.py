"""Separate finite-horizon physical accuracy pilot with straight-control witnesses.

No detection, cached V0 or navigation outputs are modified. A completed solve
is not an accepted physical ground truth. Every reported error witness is an
admissible constant control, with a continuous-time clearance lower bound.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
from pathlib import Path
from time import perf_counter

import numpy as np
import yaml
from numba import set_num_threads
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

from benchmarks.a_scenarios import load, load_profile, scene
from benchmarks.a1_gallery import vertices
from benchmarks.a_theory_validation import sha, write_json
from benchmarks import a1_plot_style as style
from fast_brt.corner import WindowGrid, WindowGrid4D
from fast_brt.theory_reference import MonotoneReference

CONFIG=Path('benchmarks/physical_reference.yaml')
OUT=Path('benchmarks/results/experiment_a/a1_physical_finite')
CACHE=Path('outputs/a1_physical_finite')


def run(name,config):
    set_num_threads(1);begun=perf_counter()
    case=next(c for c in load()['cases'] if c['id']==name)
    p=load_profile(case['robot']);world=scene(case)['w'];four=p.model.n_state==4
    archive=Path('outputs/experiment_a1_overlay')/(name+'.json')
    meta=json.loads(archive.read_text());display=meta['display'];scale=p.units.length
    center=np.array([sum(display['x_limits'])/2,sum(display['y_limits'])/2])/scale
    spacing=meta['reference']['spacing_m']/scale
    half=spacing*(meta['reference']['grid'][0]-1)/2
    T=float(config['horizon_s'][case['robot']]);start=np.asarray(case['start'])
    speed=float(start[3]) if four else p.phys['v'];theta=float(start[2])
    # Fixed query states across resolution levels, independent of PDE nodes.
    qs=np.meshgrid(np.linspace(*display['x_limits'],config['witness_xy_nodes']),
                   np.linspace(*display['y_limits'],config['witness_xy_nodes']))
    points=np.column_stack([a.ravel() for a in qs]);points=np.vstack([points,start[:2]])
    labels=['uniform XY sample']*(len(points)-1)+['scenario initial position']
    if name=='qbot_forward_A16':
        w=json.loads((OUT.parent/'a1_reference_witness/qbot_forward_A16.json').read_text())
        points=np.vstack([points,w['state_xy_theta_v'][:2]]);labels.append('archived A16 straight witness')
    time=np.linspace(0,T,int(np.ceil(T/config['witness_sample_dt_s']))+1)
    direction=np.array([np.cos(theta),np.sin(theta)])
    path=points[:,None,:]+time[None,:,None]*speed*direction
    sampled=(world.distance(path.reshape(-1,2))-p.footprint_radius).reshape(path.shape[:2])
    clearance_bound=sampled.min(axis=1)-speed*np.diff(time).max()/2
    lower_value=clearance_bound/scale
    q=np.column_stack([points/scale,np.full(len(points),theta)])
    if four:q=np.column_stack([q[:,:2],np.full(len(points),speed*p.units.time/scale),q[:,2]])
    dxs=np.linspace(*display['x_limits'],config['display_nodes']);dys=np.linspace(*display['y_limits'],config['display_nodes'])
    xx,yy=np.meshgrid(dxs,dys);dq=np.column_stack([xx.ravel()/scale,yy.ravel()/scale,np.full(xx.size,theta)])
    if four:dq=np.column_stack([dq[:,:2],np.full(xx.size,speed*p.units.time/scale),dq[:,2]])
    fields=[];rows=[]
    for factor in config['spatial_refinement']:
        g=(WindowGrid4D.around(center,half,spacing/factor,config['heading_nodes'],config['speed_nodes'],
                              p.phys['v_min']*p.units.time/scale,p.phys['v_max']*p.units.time/scale)
           if four else WindowGrid.around(center,half,spacing/factor,config['heading_nodes']))
        shape=g.shape if four else (*g.shape[:2],1,g.shape[-1])
        speeds=g.axes()[2] if four else np.array([speed*p.units.time/scale])
        op=MonotoneReference(shape,g.dx[0],g.dx[1],g.axes()[-1],speeds,
            w_max=p.phys['w_max']*p.units.time,
            a_max=p.phys['a_max']*p.units.time**2/scale if four else 0.,cfl=config['cfl'])
        steps=int(np.ceil(T/p.units.time/op.dt));dt=T/p.units.time/steps
        ratio=dt/op.dt;op.cx*=ratio;op.cy*=ratio;op.bt*=ratio;op.bv*=ratio;op.dt=dt
        gx,gy=np.meshgrid(*g.axes()[:2],indexing='ij')
        ellxy=((world.distance(np.column_stack([gx.ravel(),gy.ravel()])*scale)-p.footprint_radius)/scale).reshape(gx.shape)
        ell=np.broadcast_to(ellxy[:,:,None,None],shape).copy()
        value,stats=op.solve(ell,ell,tol=0.,budget=steps,mode='full_g')
        values=g.interpolate(value if four else value[:,:,0,:],q)
        field=g.interpolate(value if four else value[:,:,0,:],dq).reshape(xx.shape);fields.append(field)
        false_unsafe=(clearance_bound>0)&(values<0)
        deficit=np.maximum(lower_value-values,0)
        rows.append(dict(spatial_refinement=factor,spacing_m=g.dx[0]*scale,shape=list(shape),
            horizon_s=T,dt_model=dt,planned_steps=steps,actual_sweeps=stats['sweeps'],seconds=stats['seconds'],
            safe_straight_witnesses=int((clearance_bound>0).sum()),false_unsafe_witnesses=int(false_unsafe.sum()),
            max_value_lower_bound_deficit=float(deficit.max()),values=values.tolist(),
            false_unsafe_indices=np.flatnonzero(false_unsafe).tolist(),
            accuracy_status='witness_counterexample' if deficit.max()>1e-8 else 'not_certified',
            stationary_residual_not_a_finite_horizon_acceptance_test=stats['residual_F']))
        print(name,'XY',rows[-1]['spacing_m'],'steps',steps,'seconds',stats['seconds'],
              'false unsafe',rows[-1]['false_unsafe_witnesses'],flush=True)
    clear=(world.distance(np.column_stack([xx.ravel(),yy.ravel()]))-p.footprint_radius).reshape(xx.shape)
    comparisons=[]
    for i in range(1,len(rows)):
        comparisons.append(dict(coarse=rows[i-1]['spatial_refinement'],fine=rows[i]['spatial_refinement'],
            display_max_abs_difference=float(abs(fields[i]-fields[i-1]).max()),
            display_sign_disagreement=int(np.sum((fields[i]<0)!=(fields[i-1]<0)))))
    result=dict(id=name,case=case,settings=config,levels=rows,refinement_comparisons=comparisons,
        witnesses=dict(xy=points.tolist(),labels=labels,heading=theta,speed_m_s=speed,
            control='a=0, omega=0 (Burger: omega=0)',sample_dt_s=float(np.diff(time).max()),
            continuous_clearance_lower_m=clearance_bound.tolist(),continuous_value_lower_bound=lower_value.tolist()),
        source={str(f):sha(f) for f in [Path(__file__),CONFIG,archive,Path('../fast-brt/fast_brt/theory_reference.py'),Path('../fast-brt/fast_brt/corner.py')]},
        terminal='physical signed obstacle distance minus radius, divided by model length; includes room walls',
        boundary='fixed physical terminal on XY edges; periodic theta; constrained speed endpoints',
        completed=True,accuracy_certified=False,
        scope='Independent finite-horizon diagnostic. Witnesses prove finite-time safe continuations only. Refinement is not a global error bound. Do not compare with stationary method fields as if horizons matched.',
        seconds=perf_counter()-begun)
    OUT.mkdir(parents=True,exist_ok=True);CACHE.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(CACHE/(name+'.npz'),xs=dxs,ys=dys,fields=np.array(fields),clearance=clear)
    write_json(OUT/(name+'.json'),result)
    fig,axs=plt.subplots(1,len(fields),figsize=(6.5*len(fields),6),squeeze=False)
    for ax,field,row in zip(axs[0],fields,rows):
        ax.contourf(dxs,dys,(field<0).astype(int),levels=[-.5,.5,1.5],colors=['white',style.FILLS[1]])
        if field.min()<0<field.max():ax.contour(dxs,dys,field,levels=[0],colors=[style.REFERENCE],linestyles='--')
        ax.contour(dxs,dys,clear,levels=[0],colors=[style.CSPACE],linewidths=1)
        for b in case['boxes']:ax.add_patch(Polygon(vertices(b['center'],*b['half'],b['yaw']),color=style.PHYSICAL))
        bad=np.array(row['false_unsafe_indices'],int)
        if len(bad):ax.scatter(*points[bad].T,s=16,color=style.ROBOT,zorder=5)
        ax.set(title=f'XY {100*row["spacing_m"]:g} cm | {row["false_unsafe_witnesses"]} false-unsafe witnesses',
               xlabel='world x (m)',ylabel='world y (m)',aspect='equal',xlim=display['x_limits'],ylim=display['y_limits'])
    fig.suptitle(f'{name} | Physical finite-horizon diagnostic, T = {T:g} s',fontsize=15)
    fig.text(.05,.035,'Blue: computed negative value. Red: independently safe straight continuation despite negative numerical value. Accuracy NOT certified.',fontsize=9)
    fig.tight_layout(rect=(0,.07,1,.94));fig.savefig(OUT/(name+'.png'),dpi=150);plt.close(fig)
    return result


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--cases',nargs='*');ap.add_argument('--workers',type=int,default=2)
    args=ap.parse_args();config=yaml.safe_load(CONFIG.read_text());names=args.cases or config['cases']
    with ProcessPoolExecutor(args.workers) as pool:
        rows=[f.result() for f in as_completed([pool.submit(run,n,config) for n in names])]
    write_json(OUT/'summary.json',dict(config=config,cases=sorted(rows,key=lambda r:r['id']),accuracy_certified=False))


if __name__=='__main__':main()
