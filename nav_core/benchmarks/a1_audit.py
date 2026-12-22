"""Audit detected A1 snapshots without changing the online solver.

Reproduce gallery fields, compute a detected-rectangle reference, and restart
finished windows at all remaining positive residuals with the same operator.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import asdict, replace
import json
from pathlib import Path
import time
import numpy as np
from numba import set_num_threads
from scipy.ndimage import distance_transform_edt
from benchmarks.a1_gallery import detected
from benchmarks.a_scenarios import load, load_profile
from benchmarks.a_values import full_grid3, compare
from benchmarks.forward_leak import full_grid
from benchmarks.run import options, worker_inputs
from fast_brt import corner
from fast_brt.corner_numba import grid_min_value
from nav_core.safety import make_filter

CASES=['burger_A09','qbot_forward_A04','qbot_forward_A05','qbot_forward_A06']
KEYS=('center','beta','length','half_len','half_wid','collapse','shift')

def residual(V, terminal, step):
    out=np.zeros(V.size,dtype=np.float32)
    for first in range(0,V.size,100000):
        idx=np.arange(first,min(first+100000,V.size))
        new=np.minimum(V.ravel()[idx],np.minimum(terminal.ravel()[idx],V.ravel()[idx]+step.change_at(V,idx)))
        out[idx]=V.ravel()[idx]-new
    out=out.reshape(V.shape);out[terminal<=0]=0
    out[:2]=out[-2:]=0;out[:,:2]=out[:,-2:]=0
    return out

def solve(case_id):
    set_num_threads(1);begun=time.perf_counter()
    out=Path('outputs/experiment_a1_audit');out.mkdir(parents=True,exist_ok=True)
    frozen=load();case=next(c for c in frozen['cases'] if c['id']==case_id);cfg=frozen['study']
    p,_,v=worker_inputs(case['robot'],load_profile(case['robot']).sensor.range)
    with np.load(Path('outputs/experiment_a1_overlay')/(case_id+'.npz')) as a:
        fields={k:a[k].copy() for k in ['xs','ys','before','after','reference','true_clearance']}
        gallery=json.loads(str(a['metadata']))
    xs,ys=fields['xs'],fields['ys'];xx,yy=np.meshgrid(xs,ys);xy=np.column_stack([xx.ravel(),yy.ravel()])
    states=np.column_stack([xy/p.units.length,np.full(xx.size,case['start'][2])])
    four=p.model.n_state==4
    if four:states=np.column_stack([states,np.full(xx.size,p.units.speed_to_model(case['start'][3]))])
    det=detected(case,cfg,p,v);kind,kw=options(cfg,p.name,'M5');kw.update(corner_mode='sync',corner_delay='measured')
    gate=make_filter(p,kind,v,**kw);specs=[];original=gate._solve_window
    def capture(faces,spec,previous):
        specs.append(spec)
        return original(faces,spec,previous)
    gate._solve_window=capture
    model=gate.scene(np.array(case['start']),det['grid']);model.primitive_extension=True;model.window_extension=True
    np.testing.assert_allclose(model.hj_margin(states).reshape(xx.shape),fields['after'],atol=1e-10,rtol=0)
    q=model._v0_states(states);scale=max(1.,np.sqrt(v.alpha));raw_corners=model.corners
    model.corners=[];np.testing.assert_allclose(model.hj_margin(states).reshape(xx.shape),fields['before'],atol=1e-10,rtol=0)
    model.corners=raw_corners
    obstacle_faces=type(model.faces)(*(getattr(model.faces,k)[:gate._n_obstacle_faces] for k in KEYS))
    rects=obstacle_faces.rectangles()
    center=np.array([(xs[0]+xs[-1])/2,(ys[0]+ys[-1])/2])/p.units.length
    half=(xs[-1]-xs[0])/2/p.units.length+v.reach+.2;par=v.dynamics_params
    g=(corner.WindowGrid4D.around(center,half,.05,30,11,par['vMin'],par['vMax']) if four else corner.WindowGrid.around(center,half,.1,30))
    assert list(g.shape)==gallery['reference']['grid']
    terminal=corner.rectangles_terminal(g,rects,v.alpha)
    ref=full_grid(g,terminal,par,v.horizon) if four else full_grid3(g,terminal,v.horizon)
    fields['fitted_reference']=g.interpolate(ref,q).reshape(xx.shape)/scale
    terminal_q=np.full(len(xy),np.inf)
    for c,hl,hw,beta in rects:
        rel=xy/p.units.length-c;t=np.array([np.cos(beta),np.sin(beta)]);n=np.array([-np.sin(beta),np.cos(beta)])
        terminal_q=np.minimum(terminal_q,np.maximum(np.abs(rel@t)-hl,np.sqrt(v.alpha)*(np.abs(rel@n)-hw)))
    fields['rectangle_terminal']=terminal_q.reshape(xx.shape)
    reports=[];restarted=[];covers=np.zeros(len(xy),bool)
    for j,(w,spec) in enumerate(zip(raw_corners,specs)):
        sub=type(model.faces)(*(getattr(model.faces,k)[list(spec.faces)] for k in KEYS))
        U=grid_min_value(v,w.grid,sub).astype(np.float32);term=corner.rectangles_terminal(w.grid,sub.rectangles(),v.alpha)
        if four:
            step=corner.Stepper4D(w.grid,corner.cfl_dt_4d(w.grid,par['aMax'],par['wMax']),par['aMax'],par['wMax'],par.get('uMode','max'),v_limits=(par['vMin'],par['vMax']))
            step.fixed_bounds=step.deriv_bounds_v(U)
        else:step=corner.Stepper(w.grid,corner.cfl_dt(w.grid,par['v'],par['wMax']),par['v'],par['wMax'],par.get('uMode','max'))
        res=residual(w.value,term,step);region=res>1e-4
        V,stats=corner.stationary_update(w.value,term,step,region=region,frozen=term<=0,edge=2,tol=1e-4,max_sweeps=8000,backend='numba')
        final_res=residual(V,term,step);restarted.append(replace(w,value=V));covers|=w.covers(q)
        reports.append(dict(center_m=(np.array(w.grid.center)*p.units.length).tolist(),half_m=w.grid.half*p.units.length,usable_half_m=(w.grid.half-w.edge)*p.units.length,grid=list(w.grid.shape),faces=list(spec.faces),pairs=[(np.asarray(pt)*p.units.length).tolist()+[int(i),int(k)] for pt,i,k in spec.pairs],baseline=asdict(w.stats),residual_max=float(res.max()),residual_gt_tol=int(region.sum()),restart=asdict(stats),remaining_residual_max=float(final_res.max()),remaining_residual_gt_tol=int((final_res>1e-4).sum()),bounds_initial=[float(x) for x in step.fixed_bounds] if four else None,bounds_final=[float(x) for x in step.deriv_bounds_v(w.value)] if four else None))
        np.savez_compressed(out/f'{case_id}_window{j}.npz',baseline=w.value,restarted=V,initial=U,terminal=term,residual=res)
        print(case_id,'window',j,'residual',int(region.sum()),'restart',stats.point_updates,flush=True)
    model.corners=restarted;fields['restarted']=model.hj_margin(states).reshape(xx.shape)
    fields['covered']=covers.reshape(xx.shape)
    focus=np.asarray(case['focus']);direction=np.asarray(case['start'][:2])-focus
    fields['approach_side']=((xy-focus)@direction>=0).reshape(xx.shape)
    fields['physical_free']=fields['true_clearance']>0;fields['fitted_free']=fields['rectangle_terminal']>0
    i,j,inside=det['grid'].world_to_cell(xy);known=np.zeros(len(xy),bool);known[inside]=det['grid'].state()[i[inside],j[inside]]==1
    fields['observed_free']=known.reshape(xx.shape);metrics={}
    for name,mask in dict(physical_free=fields['physical_free'],approach_free=fields['physical_free']&fields['approach_side'],observed_approach_free=fields['physical_free']&fields['approach_side']&fields['observed_free'],fitted_free=fields['fitted_free']).items():
        metrics[name]={}
        for rname in ['reference','fitted_reference']:
            ref=fields[rname];counts=compare(fields['before'],fields['after'],ref,mask)
            miss=mask&(fields['after']>=0)&(ref<0)
            counts.update(restarted_miss=int((mask&(fields['restarted']>=0)&(ref<0)).sum()),miss_outside_windows=int((miss&~fields['covered']).sum()),miss_inside_fitted_rectangles=int((miss&~fields['fitted_free']).sum()))
            dist=distance_transform_edt(fields['after']>=0,sampling=(ys[1]-ys[0],xs[1]-xs[0]))
            counts['max_miss_distance_to_computed_set_m']=float(dist[miss].max()) if miss.any() else 0.
            counts['reference_range_at_misses']=[float(ref[miss].min()),float(ref[miss].max())] if miss.any() else None
            metrics[name][rname]=counts
    meta=dict(case=case,windows=reports,metrics=metrics,wall_s=time.perf_counter()-begun,reference_scope='detected obstacle rectangles only; no frontier; same grid/horizon as gallery physical reference',approach_mask='physical-free XY points on initial-state side of focus: dot(xy-focus,start_xy-focus)>=0; diagnostic only')
    np.savez_compressed(out/(case_id+'.npz'),**fields,metadata=json.dumps(meta))
    (out/(case_id+'.json')).write_text(json.dumps(meta,indent=2)+'\n');gate.close()
    print(case_id,'DONE',round(meta['wall_s'],1),flush=True);return meta

def sdf_reference(case_id):
    """Same detected rectangles, Euclidean signed-distance terminal encoding."""
    set_num_threads(1)
    folder=Path('outputs/experiment_a1_audit')
    with np.load(folder/(case_id+'.npz')) as a:
        d={k:a[k].copy() for k in a.files if k!='metadata'};meta=json.loads(str(a['metadata']))
    gm=json.loads((Path('outputs/experiment_a1_overlay')/(case_id+'.json')).read_text())
    case=meta['case'];p,_,v=worker_inputs(case['robot'],load_profile(case['robot']).sensor.range)
    xs,ys=d['xs'],d['ys'];center=np.array([(xs[0]+xs[-1])/2,(ys[0]+ys[-1])/2])/p.units.length
    half=(xs[-1]-xs[0])/2/p.units.length+v.reach+.2;par=v.dynamics_params;four=p.model.n_state==4
    g=(corner.WindowGrid4D.around(center,half,.05,30,11,par['vMin'],par['vMax']) if four else corner.WindowGrid.around(center,half,.1,30))
    gx,gy=np.meshgrid(*g.axes()[:2],indexing='ij');plane=np.full(gx.shape,np.inf)
    for cx,cy,hl,hw,beta in gm['rectangle_approximation']:
        rx=gx-cx/p.units.length;ry=gy-cy/p.units.length
        qx=np.abs(np.cos(beta)*rx+np.sin(beta)*ry)-hl/p.units.length
        qy=np.abs(-np.sin(beta)*rx+np.cos(beta)*ry)-hw/p.units.length
        plane=np.minimum(plane,np.hypot(np.maximum(qx,0),np.maximum(qy,0))+np.minimum(np.maximum(qx,qy),0))
    ell=np.broadcast_to(plane.reshape(plane.shape+(1,)*(len(g.shape)-2)),g.shape)
    full=full_grid(g,ell,par,v.horizon) if four else full_grid3(g,ell,v.horizon)
    xx,yy=np.meshgrid(xs,ys);q=np.column_stack([xx.ravel()/p.units.length,yy.ravel()/p.units.length,np.full(xx.size,case['start'][2])])
    if four:q=np.column_stack([q[:,:2],np.full(xx.size,p.units.speed_to_model(case['start'][3])),q[:,2]])
    ref=g.interpolate(full,q).reshape(xx.shape);mask=d['physical_free']&d['approach_side']
    miss=mask&(d['after']>=0)&(d['reference']<0)
    result=dict(case=case_id,grid=list(g.shape),encoding='min rectangle Euclidean signed distance',
                miss=int((mask&(d['after']>=0)&(ref<0)).sum()),physical_miss=int(miss.sum()),
                physical_miss_also_sdf_negative=int((miss&(ref<0)).sum()))
    np.savez_compressed(folder/(case_id+'_sdf.npz'),reference=ref,metadata=json.dumps(result))
    print(result,flush=True)
    return result


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--cases',nargs='+',default=CASES);ap.add_argument('--workers',type=int,default=2);ap.add_argument('--sdf-only',action='store_true');args=ap.parse_args();results=[]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for job in as_completed([pool.submit(sdf_reference if args.sdf_only else solve,c) for c in args.cases]):results.append(job.result())
    target='a1_encoding.json' if args.sdf_only else 'a1_audit.json'
    Path('benchmarks/results/experiment_a',target).write_text(json.dumps(results,indent=2)+'\n')
if __name__=='__main__':main()
