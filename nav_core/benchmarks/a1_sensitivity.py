"""Follow-up to a1_audit: residual reactivation, larger windows, and half XY spacing.

Diagnostic only: no runtime defaults or archived A1 results are changed.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path
import json,time
from dataclasses import replace,asdict
import numpy as np
from numba import set_num_threads
from benchmarks.a_convergence import residual3,residual4
from benchmarks.a1_audit import CASES
from benchmarks.a1_gallery import detected
from benchmarks.a_scenarios import load,load_profile,scene
from benchmarks.a_values import full_grid3
from benchmarks.forward_leak import full_grid
from benchmarks.run import options,worker_inputs
from fast_brt import corner
from nav_core.safety import make_filter,Scene


def solve(case_id):
    set_num_threads(1);begun=time.perf_counter();folder=Path('outputs/experiment_a1_audit');out=Path('outputs/experiment_a1_sensitivity');out.mkdir(parents=True,exist_ok=True)
    with np.load(folder/(case_id+'.npz')) as a:
        fields={k:a[k].copy() for k in a.files if k!='metadata'};meta=json.loads(str(a['metadata']))
    case=meta['case'];cfg=load()['study'];p,_,v=worker_inputs(case['robot'],load_profile(case['robot']).sensor.range)
    par=v.dynamics_params;four=p.model.n_state==4;scale=np.sqrt(v.alpha)
    xs,ys=fields['xs'],fields['ys'];xx,yy=np.meshgrid(xs,ys);xy=np.column_stack([xx.ravel(),yy.ravel()])
    z=np.column_stack([xy/p.units.length,np.full(xx.size,case['start'][2])])
    if four:z=np.column_stack([z,np.full(xx.size,p.units.speed_to_model(case['start'][3]))])
    det=detected(case,cfg,p,v);kind,kw=options(cfg,p.name,'M4');gate=make_filter(p,kind,v,**kw);model=gate.scene(np.asarray(case['start']),det['grid'])
    model.primitive_extension=True;model.window_extension=True;q=model._v0_states(z)
    complete=fields['after'].copy();expanded=fields['before'].copy();history=[]
    def grid(center,half,dx):
        return (corner.WindowGrid4D.around(center,half,dx,30,11,par['vMin'],par['vMax']) if four else corner.WindowGrid.around(center,half,dx,30))
    for j,w in enumerate(meta['windows']):
        g=grid(np.array(w['center_m'])/p.units.length,w['half_m']/p.units.length,.05 if four else .1)
        assert list(g.shape)==w['grid']
        with np.load(folder/f'{case_id}_window{j}.npz') as a:W=a['baseline'].copy();U=a['initial'];ell=a['terminal']
        baseline=W.copy();frozen=ell<=0;frozen[:2]=frozen[-2:]=True;frozen[:,:2]=frozen[:,-2:]=True
        if four:
            step=corner.Stepper4D(g,corner.cfl_dt_4d(g,par['aMax'],par['wMax']),par['aMax'],par['wMax'],v_limits=(par['vMin'],par['vMax']));step.fixed_bounds=step.deriv_bounds_v(U)
        else:step=corner.Stepper(g,corner.cfl_dt(g,par['v'],par['wMax']),par['v'],par['wMax'])
        def residual(W):
            args=(W.ravel(),ell.ravel(),frozen.ravel(),np.array(g.shape),np.array(step.dxs),step.dt,step.cos,step.sin)
            r=(residual4(*args,step.v,np.float32(step.a_max),np.float32(step.w_max),np.float32(step.v_min),np.float32(step.v_max),*step.fixed_bounds) if four else residual3(*args,np.float32(step.w_max)))
            return r.reshape(g.shape)
        r=residual(W);passes=[]
        for n in range(200):
            if not (r>1e-4).any():break
            prev=W;W,stats=corner.stationary_update(W,ell,step,tol=1e-4,max_sweeps=8000,edge=2,region=r>1e-4,frozen=ell<=0,backend='numba');r=residual(W)
            assert np.all(W<=prev) and np.array_equal(W[frozen],baseline[frozen])
            passes.append(dict(sweeps=stats.sweeps,updates=stats.point_updates,max_residual=float(r.max()),over_tol=int((r>1e-4).sum())))
        edge=(w['half_m']-w['usable_half_m'])/p.units.length
        win=corner.CornerWindow(g,W,edge,tuple(w['faces']),len(w['pairs']),stats)
        complete=np.minimum(complete,Scene._extended_margin(win,q,scale).reshape(xx.shape))
        # Same geometry and operator, larger solve/query window; retain full-horizon seeds.
        larger=grid(g.center,g.half+1.,float(g.dx[0]));pairs=[(np.array(pair[:2])/p.units.length,int(pair[2]),int(pair[3])) for pair in w['pairs']]
        spec=corner.WindowSpec(larger,tuple(w['faces']),pairs)
        wide=corner.solve_window(v,model.faces,spec,warm_start='cold',reach=v.reach,max_sweeps=8000)
        expanded=np.minimum(expanded,Scene._extended_margin(wide,q,scale).reshape(xx.shape))
        history.append(dict(residual_passes=passes,final_residual_max=float(r.max()),max_drop=float((baseline-W).max()),expanded_grid=list(larger.shape),expanded_half_m=larger.half*p.units.length,expanded_stats=asdict(wide.stats)))
        print(case_id,'residual reactivation',len(passes),float(r.max()),'expanded',larger.shape,flush=True)
    fields['residual_reactivated']=complete;fields['expanded']=expanded
    center=np.array([(xs[0]+xs[-1])/2,(ys[0]+ys[-1])/2])/p.units.length
    half=(xs[-1]-xs[0])/2/p.units.length+v.reach+.2;g=grid(center,half,.025 if four else .05)
    gx,gy=np.meshgrid(*g.axes()[:2],indexing='ij')
    plane=((scene(case)['w'].distance(np.column_stack([gx.ravel(),gy.ravel()])*p.units.length)-p.footprint_radius)/p.units.length).reshape(gx.shape)
    term=np.broadcast_to(plane.reshape(plane.shape+(1,)*(len(g.shape)-2)),g.shape)
    full=full_grid(g,term,par,v.horizon) if four else full_grid3(g,term,v.horizon)
    fields['physical_fine']=g.interpolate(full,q).reshape(xx.shape);del full
    print(case_id,'physical fine complete',g.shape,flush=True)
    rects=model.faces.rectangles()[:gate._n_obstacle_faces]
    term=corner.rectangles_terminal(g,rects,v.alpha)
    full=full_grid(g,term,par,v.horizon) if four else full_grid3(g,term,v.horizon)
    fields['fitted_fine']=g.interpolate(full,q).reshape(xx.shape)/scale;del full
    mask=fields['physical_free']&fields['approach_side'];metrics={}
    for ref in ['reference','fitted_reference','physical_fine','fitted_fine']:
        metrics[ref]={k:int((mask&(fields[k]>=0)&(fields[ref]<0)).sum()) for k in ['before','after','residual_reactivated','expanded']}
    meta.update(sensitivity=dict(windows=history,reference_fine_grid=list(g.shape),reference_fine_spacing_m=float(g.dx[0])*p.units.length,metrics_approach_free=metrics,wall_s=time.perf_counter()-begun))
    np.savez_compressed(out/(case_id+'.npz'),**fields,metadata=json.dumps(meta));(out/(case_id+'.json')).write_text(json.dumps(meta,indent=2)+'\n');gate.close()
    print(case_id,'DONE',json.dumps(metrics),flush=True);return meta


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--cases',nargs='+',default=CASES);ap.add_argument('--workers',type=int,default=2);args=ap.parse_args();records=[]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for task in as_completed([pool.submit(solve,c) for c in args.cases]):
            records.append(task.result());Path('benchmarks/results/experiment_a/a1_sensitivity.json').write_text(json.dumps(records,indent=2)+'\n')
if __name__=='__main__':main()
