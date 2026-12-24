"""Paired terminal-cap regression on archived detected-geometry snapshots.

Recompute only the local windows, never the physical reference or A2 runs.
Original arrays/gallery/results remain untouched. Run from nav_core.
"""
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from numba import set_num_threads

from benchmarks.a1_window_walkthrough import read_case
from benchmarks.a1_audit import KEYS, residual
from benchmarks.a1_gallery import detected
from benchmarks.a_scenarios import axis, load, load_profile, scene
from benchmarks.run import options, worker_inputs
from fast_brt import corner
from fast_brt.corner_numba import grid_min_value
from nav_core.safety import Scene, make_filter

CASES = ['burger_A09','qbot_forward_A04','qbot_forward_A05','qbot_forward_A06']
OUT = Path('outputs/experiment_a1_terminal_cap')
INPUTS = []


def record(path):
    INPUTS.append(path)
    return path


def classifications(field, reference, mask):
    return dict(miss=int((mask & (field>=0) & (reference<0)).sum()),
                extra=int((mask & (field<0) & (reference>=0)).sum()))


def residual_summary(v, grid, value, terminal, initial):
    """Independent whole-window downward residual, excluding frozen nodes.

    Match each run's initialization-dependent 4D bounds. This diagnoses queue
    termination; it is not an error bound to the stationary or continuous BRT.
    """
    p = v.dynamics_params
    if len(grid.shape) == 4:
        a, w = abs(p.get('aMax', 1.)), abs(p.get('wMax', 1.))
        step = corner.Stepper4D(grid, corner.cfl_dt_4d(grid, a, w), a, w,
                                p.get('uMode', 'max'),
                                v_limits=(p.get('vMin', 0.), p.get('vMax', 2.)))
        step.fixed_bounds = step.deriv_bounds_v(initial)
    else:
        speed, w = p.get('v', 1.), p.get('wMax', 1.)
        step = corner.Stepper(grid, corner.cfl_dt(grid, abs(speed), abs(w)),
                             speed, w, p.get('uMode', 'max'))
    r = residual(value, terminal, step)
    return dict(maximum=float(r.max()), above_tol=int((r>1e-4).sum()),
                fixed_bounds=[float(x) for x in step.fixed_bounds] if len(grid.shape)==4 else None,
                scope='Independent NumPy downward residual on unfrozen nodes; raw value units, tolerance 1e-4.')


def run_case(case_id):
    case,p,v,gate,model,spec,saved,meta = read_case(case_id)
    for suffix in ['.json','_window0.npz']:
        record(Path('outputs/experiment_a1_audit')/(case_id+suffix))
    with np.load(record(Path('outputs/experiment_a1_overlay')/(case_id+'.npz'))) as a:
        xs,ys,reference,clearance = (a[k].copy() for k in ['xs','ys','reference','true_clearance'])
    grid=spec.grid
    sub=type(model.faces)(*(getattr(model.faces,k)[list(spec.faces)] for k in KEYS))
    raw=grid_min_value(v,grid,sub).astype(corner.DTYPE)
    np.testing.assert_array_equal(raw,saved['initial'])
    ell=corner.rectangles_terminal(grid,[model.faces.rectangles()[k] for k in spec.faces],v.alpha)
    np.testing.assert_array_equal(ell,saved['terminal'])
    clipped=np.minimum(raw,ell)
    suspect=(ell<=0)&(raw>0)
    q=grid.lo+np.argwhere(suspect)*grid.dx
    native_states=q[:,[0,1,3,2]] if len(grid.shape)==4 else q
    xx,yy=np.meshgrid(xs,ys)
    xy=np.column_stack([xx.ravel(),yy.ravel()])
    start=np.asarray(case['start'])
    states=np.column_stack([xy/p.units.length,np.full(xx.size,start[2])])
    if len(grid.shape)==4:
        states=np.column_stack([states,np.full(xx.size,p.units.speed_to_model(start[3]))])
    approach=((xy-np.asarray(case['focus']))@(start[:2]-case['focus'])>=0).reshape(xx.shape)
    mask=(clearance>0)&approach
    model.primitive_extension=model.window_extension=True
    before=model.hj_margin(states).reshape(xx.shape)
    native_before=model.hj_margin(native_states)
    extra=dict(reach=v.reach,max_sweeps=8000) if gate.corner_reach is not None else {}
    begin=time.perf_counter()
    # Keep this historical P0 diagnostic isolated from the subsequent P1 change.
    new=corner.solve_window(v,model.faces,spec,backend='numba',warm_start='active_set',
                           residual_reactivation=False,commit_small_changes=True,**extra)
    wall=time.perf_counter()-begin
    assert np.all(new.value<=ell)
    np.testing.assert_array_equal(new.value[ell<=0],clipped[ell<=0])
    model.corners=[new]
    after=model.hj_margin(states).reshape(xx.shape)
    native_after=model.hj_margin(native_states)
    result=dict(case=case_id,grid=list(grid.shape),
        initial_upper_violation_gt_tol=int((raw-ell>1e-4).sum()),
        initial_max_upper_excess=float((raw-ell).max()),
        capped_upper_violation=int((clipped>ell).sum()),
        frozen_positive_before=int(((ell<=0)&(saved['baseline']>0)).sum()),
        frozen_positive_after=int(((ell<=0)&(new.value>0)).sum()),
        native_scene_positive_before=int((native_before>0).sum()),
        native_scene_positive_after=int((native_after>0).sum()),
        native_scene_positive_above_1e_10_after=int((native_after>1e-10).sum()),
        physical_reference_before=classifications(before,reference,mask),
        physical_reference_after=classifications(after,reference,mask),
        residual_before=residual_summary(v,grid,saved['baseline'],ell,raw),
        residual_after=residual_summary(v,grid,new.value,ell,clipped),
        window_increases_gt_tol=int((new.value-saved['baseline']>1e-4).sum()),
        window_decreases_gt_tol=int((saved['baseline']-new.value>1e-4).sum()),
        new_stats=asdict(new.stats),new_wall_s=wall,
        scope='Frozen snapshot, identical geometry/grid/seeds/tolerance. Original archived field versus terminal-capped solve. Physical-reference counts use the approach-side mask, not formal ideal A1 counts.')
    np.savez_compressed(OUT/(case_id+'.npz'),before=before,after=after,reference=reference,
                        mask=mask,window_after=new.value,metadata=json.dumps(result))
    gate.close()
    print(case_id,'frozen positive',result['frozen_positive_before'],'->',result['frozen_positive_after'],
          'physical misses',result['physical_reference_before']['miss'],'->',result['physical_reference_after']['miss'],flush=True)
    return result


def corridor():
    data=load();case=next(c for c in data['cases'] if c['id']=='burger_A15')
    p,_,v=worker_inputs(case['robot'],load_profile(case['robot']).sensor.range)
    det=detected(case,data['study'],p,v)
    state=np.asarray(case['start']).copy();state[:2]+=.2*axis(state[2])
    world=scene(case)['w'];pose=p.sensor_pose(state)
    angles=np.arange(p.sensor.n_rays)*p.sensor.fov/p.sensor.n_rays
    det['grid'].integrate_scan(pose,angles,world.raycast(pose[:2],angles+pose[2],p.sensor.range),p.sensor.range,p.sensor.range_min)
    with np.load(record(Path('outputs/experiment_a1_audit/burger_A15_resolution.npz'))) as a:
        s,r,old=(a[k].copy() for k in ['s','r','baseline'])
        historical=json.loads(str(a['metadata']))
    ss,rr=np.meshgrid(s,r)
    tangent=axis(case['rotation']+np.pi);normal=axis(case['rotation']+np.pi/2)
    xy=ss[...,None]*tangent+rr[...,None]*normal
    states=np.column_stack([xy.reshape(-1,2)/p.units.length,np.full(ss.size,case['start'][2])])
    kind,kw=options(data['study'],p.name,'M5')
    kw.update(corner_mode='sync',corner_delay='measured')
    gate=make_filter(p,kind,v,**kw)
    gate._solve_window=lambda faces,spec,previous: corner.solve_window(v,faces,spec,previous=previous,
        warm_start='active_set',backend='numba',residual_reactivation=False,commit_small_changes=True)
    model=gate.scene(state,det['grid'])
    n=gate._n_obstacle_faces
    faces=type(model.faces)(*(getattr(model.faces,k)[:n] for k in KEYS))
    obs=Scene(v,faces,None,gate.clearance,gate.horizon,corners=model.corners)
    obs.primitive_extension=obs.window_extension=True
    after=obs.hj_margin(states).reshape(ss.shape)*p.units.length
    probe=np.argmin(abs(s+.45))
    summaries=[]
    for name,field in [('archived_before',old),('terminal_cap',after)]:
        closed=np.flatnonzero(field.max(axis=0)<=0)
        summaries.append(dict(variant=name,center_margin_m=float(field[len(r)//2,probe]),
                              closed_cross_sections=len(closed),
                              closed_s_range=[float(s[closed[0]]),float(s[closed[-1]])] if len(closed) else None))
    result=dict(case=case['id'],snapshot_advance_m=.2,variants=summaries,
                witness_clearance_lower_bound_m=historical['witness']['continuous_straight_then_loiter_clearance_lower_bound_m'],
                scope='Known feasible corridor negative control; obstacle-only queries, default grid. Initialization fix is not expected to remove numerical conservativeness.')
    np.savez_compressed(OUT/'burger_A15.npz',s=s,r=r,before=old,after=after,metadata=json.dumps(result))
    gate.close();print('burger_A15',summaries,flush=True)
    return result


def main():
    set_num_threads(1);OUT.mkdir(parents=True,exist_ok=True)
    sources=[Path('../fast-brt/fast_brt/corner.py'),Path(__file__),Path('benchmarks/a1_window_walkthrough.py'),Path('benchmarks/a1_audit.py')]
    # Hash input archives before the audit and verify they are unchanged at exit.
    archives=list(Path('outputs/experiment_a1_audit').glob('*.npz'))+list(Path('outputs/experiment_a1_overlay').glob('*.npz'))
    old_hash={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in archives}
    result=dict(date='2026-12-22',cases=[run_case(c) for c in CASES],corridor=corridor())
    assert all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==h for p,h in old_hash.items())
    result['input_and_source_sha256']={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in INPUTS+sources}
    result['historical_arrays_unchanged']=True
    Path('benchmarks/results/experiment_a/a1_terminal_cap.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':main()
