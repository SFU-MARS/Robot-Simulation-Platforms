"""Post-terminal-cap stopping regression; preserve all earlier A1/A2 archives.

Run from nav_core. Each completed case has its own JSON checkpoint. Optional
full-Jacobi controls update every unfrozen node under the same fixed operator.
"""
import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from numba import set_num_threads

from benchmarks.a1_terminal_cap import CASES, classifications, residual_summary
from benchmarks.a1_window_walkthrough import read_case
from benchmarks.a1_audit import KEYS
from benchmarks.a1_gallery import detected
from benchmarks.a_scenarios import axis, load, load_profile, scene
from benchmarks.run import options, worker_inputs
from fast_brt import corner
from fast_brt.corner_numba import grid_min_value
from nav_core.safety import Scene, make_filter

OUT = Path('outputs/experiment_a1_reactivation')
RESULTS = Path('benchmarks/results/experiment_a/reactivation')


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def operator(v, grid, initial):
    p = v.dynamics_params
    if initial.ndim == 4:
        a, w = abs(p['aMax']), abs(p['wMax'])
        step = corner.Stepper4D(grid, corner.cfl_dt_4d(grid, a, w), a, w,
                               p.get('uMode', 'max'), v_limits=(p['vMin'], p['vMax']))
        step.fixed_bounds = step.deriv_bounds_v(initial)
    else:
        speed, w = p.get('v', 1.), p.get('wMax', 1.)
        step = corner.Stepper(grid, corner.cfl_dt(grid, abs(speed), abs(w)),
                              speed, w, p.get('uMode', 'max'))
    return step


def full_jacobi(initial, ell, step, frozen, cap):
    """Independent schedule: every unfrozen node, every sweep, same initializer/boundary."""
    value = initial.copy()
    start = time.perf_counter()
    for sweeps in range(cap+1):
        residual = corner.downward_residual(value, ell, step, frozen, 'numba')
        if residual.max() <= 1e-4 or sweeps == cap:
            break
        value -= residual
    return value, dict(sweeps=sweeps, converged=bool(residual.max()<=1e-4),
                       residual_max=float(residual.max()), wall_s=time.perf_counter()-start,
                       scope='Full Jacobi from the same W0, fixed bounds and frozen values; not a physical BRT reference.')


def run_case(case_id, full_reference=False, small_writes=None):
    case,p,v,gate,model,spec,saved,meta = read_case(case_id)
    source = Path('outputs/experiment_a1_terminal_cap')/(case_id+'.npz')
    before_hash = sha(source)
    with np.load(source) as a:
        old_window, old_field, ref, mask = (a[k].copy() for k in ['window_after','after','reference','mask'])
    overlay = Path('outputs/experiment_a1_overlay')/(case_id+'.npz')
    with np.load(overlay) as a:
        xx,yy = np.meshgrid(a['xs'],a['ys'])
    xy = np.column_stack([xx.ravel(),yy.ravel()])
    states = np.column_stack([xy/p.units.length,np.full(len(xy),case['start'][2])])
    if p.model.n_state == 4:
        states = np.column_stack([states,np.full(len(xy),p.units.speed_to_model(case['start'][3]))])
    sub = type(model.faces)(*(getattr(model.faces,k)[list(spec.faces)] for k in KEYS))
    raw = grid_min_value(v,spec.grid,sub).astype(corner.DTYPE)
    ell = saved['terminal']; initial = np.minimum(raw,ell)
    frozen = ell<=0
    frozen[:2] = frozen[-2:] = True; frozen[:,:2] = frozen[:,-2:] = True
    step = operator(v,spec.grid,initial)
    corner.downward_residual(initial,ell,step,frozen,'numba')  # warm read-only compilation before timing
    extra = dict(reach=v.reach,max_sweeps=8000) if gate.corner_reach is not None else {}
    cap = extra.get('max_sweeps',2000)
    variants = []; arrays = dict(reference=ref,mask=mask,xs=xx[0],ys=yy[:,0])
    model.primitive_extension = model.window_extension = True
    for name,enabled in [('queue_only',False),('reactivation',True)]:
        start = time.perf_counter()
        window = corner.solve_window(v,model.faces,spec,backend='numba',warm_start='active_set',
                                     residual_reactivation=enabled,commit_small_changes=small_writes if enabled else True,**extra)
        wall = time.perf_counter()-start
        assert window.stats.sweeps <= cap
        assert np.all(window.value<=ell)
        np.testing.assert_array_equal(window.value[frozen],initial[frozen])
        independent = residual_summary(v,spec.grid,window.value,ell,initial)
        assert independent['above_tol'] == window.stats.residual_above_tol
        assert independent['maximum'] == window.stats.residual_max
        assert window.stats.converged == (independent['above_tol']==0)
        model.corners=[window]
        field = model.hj_margin(states).reshape(xx.shape)
        if not enabled:
            np.testing.assert_array_equal(window.value,old_window)
            np.testing.assert_array_equal(field,old_field)
        elif small_writes is None:
            # Default closure must preserve the historical first pass, then only lower it.
            assert np.all(window.value<=old_window)
            assert np.all(field<=old_field+1e-12)
        variants.append(dict(name=name,stats=asdict(window.stats),wall_s=wall,
                             independent_residual=independent,physical_reference=classifications(field,ref,mask)))
        arrays[name]=field;arrays[name+'_window']=window.value
        print(case_id,name,'residual',independent['maximum'],'nodes',independent['above_tol'],
              'sweeps',window.stats.sweeps,'checks',window.stats.residual_checks,'wall',round(wall,3),flush=True)
    if full_reference:
        full,stats = full_jacobi(initial,ell,step,frozen,cap)
        difference = np.abs(full-arrays['reactivation_window'])
        stats['max_abs_difference_to_active']=float(difference.max())
        stats['p99_abs_difference_to_active']=float(np.quantile(difference,.99))
        stats['native_sign_disagreements']=int(((full<0)!=(arrays['reactivation_window']<0)).sum())
        variants.append(dict(name='full_jacobi',stats=stats));arrays['full_jacobi_window']=full
        print(case_id,'full_jacobi',stats,flush=True)
    assert sha(source)==before_hash
    result = dict(case=case_id,date='2026-12-22',grid=list(spec.grid.shape),sweep_budget=cap,variants=variants,
                  input_sha256={str(source):before_hash,str(overlay):sha(overlay)},historical_arrays_unchanged=True,
                  scope='Same detected snapshot/terminal/grid/frozen values/global CFL. Physical-reference counts are approach-side discrete sample sign disagreements; no A2 rerun.')
    np.savez_compressed(OUT/(case_id+'.npz'),**arrays)
    gate.close()
    return result


def corridor(small_writes=None):
    manifest=load();case=next(c for c in manifest['cases'] if c['id']=='burger_A15')
    p,_,v=worker_inputs(case['robot'],load_profile(case['robot']).sensor.range)
    det=detected(case,manifest['study'],p,v)
    state=np.asarray(case['start']).copy();state[:2]+=.2*axis(state[2])
    world=scene(case)['w'];pose=p.sensor_pose(state)
    angles=np.arange(p.sensor.n_rays)*p.sensor.fov/p.sensor.n_rays
    det['grid'].integrate_scan(pose,angles,world.raycast(pose[:2],angles+pose[2],p.sensor.range),p.sensor.range,p.sensor.range_min)
    source=Path('outputs/experiment_a1_terminal_cap/burger_A15.npz');before_hash=sha(source)
    with np.load(source) as a:
        s,r,old=(a[k].copy() for k in ['s','r','after'])
        witness=json.loads(str(a['metadata']))['witness_clearance_lower_bound_m']
    ss,rr=np.meshgrid(s,r)
    xy=ss[...,None]*axis(case['rotation']+np.pi)+rr[...,None]*axis(case['rotation']+np.pi/2)
    states=np.column_stack([xy.reshape(-1,2)/p.units.length,np.full(ss.size,case['start'][2])])
    variants=[];arrays=dict(s=s,r=r)
    for name,enabled in [('queue_only',False),('reactivation',True)]:
        kind,kw=options(manifest['study'],p.name,'M5');kw.update(corner_mode='sync',corner_delay='measured')
        gate=make_filter(p,kind,v,**kw)
        gate._solve_window=lambda faces,spec,previous: corner.solve_window(v,faces,spec,warm_start='active_set',
            previous=previous,backend='numba',residual_reactivation=enabled,
            commit_small_changes=small_writes if enabled else True)
        start=time.perf_counter();model=gate.scene(state,det['grid']);wall=time.perf_counter()-start
        n=gate._n_obstacle_faces
        faces=type(model.faces)(*(getattr(model.faces,k)[:n] for k in KEYS))
        obs=Scene(v,faces,None,gate.clearance,gate.horizon,corners=model.corners)
        obs.primitive_extension=obs.window_extension=True
        field=obs.hj_margin(states).reshape(ss.shape)*p.units.length
        if not enabled:np.testing.assert_array_equal(field,old)
        closed=np.flatnonzero(field.max(axis=0)<=0)
        row=dict(name=name,center_margin_m=float(field[len(r)//2,np.argmin(abs(s+.45))]),
                 closed_cross_sections=len(closed),
                 closed_s_range=[float(s[closed[0]]),float(s[closed[-1]])] if len(closed) else None,
                 window_stats=[asdict(w.stats) for w in model.corners],scene_wall_s=wall)
        variants.append(row);arrays[name]=field;gate.close();print('burger_A15',row,flush=True)
    assert sha(source)==before_hash
    np.savez_compressed(OUT/'burger_A15.npz',**arrays)
    return dict(case='burger_A15',date='2026-12-22',snapshot_advance_m=.2,variants=variants,
                witness_clearance_lower_bound_m=witness,input_sha256={str(source):before_hash},historical_arrays_unchanged=True,
                scope='Obstacle-only feasible-witness negative control at the default grid, identical scans.')


def main():
    global OUT, RESULTS
    parser=argparse.ArgumentParser()
    parser.add_argument('--cases',nargs='+',default=CASES+['burger_A15'],choices=CASES+['burger_A15'])
    parser.add_argument('--full-reference',nargs='*',default=['burger_A09'],choices=CASES)
    modes=parser.add_mutually_exclusive_group()
    modes.add_argument('--scan-only',action='store_true',help='Retain small writes on every pass; diagnostic only.')
    modes.add_argument('--threshold-initial',action='store_true',help='Suppress small writes from the first pass too; diagnostic only.')
    args=parser.parse_args();set_num_threads(1)
    if args.scan_only:
        OUT=OUT.with_name(OUT.name+'_scan_only');RESULTS=RESULTS.with_name(RESULTS.name+'_scan_only')
    if args.threshold_initial:
        OUT=OUT.with_name(OUT.name+'_threshold_initial');RESULTS=RESULTS.with_name(RESULTS.name+'_threshold_initial')
    small_writes=True if args.scan_only else False if args.threshold_initial else None
    OUT.mkdir(parents=True,exist_ok=True);RESULTS.mkdir(parents=True,exist_ok=True)
    sources=[Path(__file__),Path('../fast-brt/fast_brt/corner.py'),Path('../fast-brt/fast_brt/corner_numba.py'),
             Path('benchmarks/a1_terminal_cap.py'),Path('benchmarks/a1_window_walkthrough.py'),
             Path('benchmarks/a1_audit.py'),Path('nav_core/safety/scene.py')]
    for name in args.cases:
        result=corridor(small_writes) if name=='burger_A15' else run_case(name,name in args.full_reference,small_writes)
        result['small_change_policy']='initial_only' if small_writes is None else 'always' if small_writes else 'never'
        result['source_sha256']={str(p):sha(p) for p in sources}
        (RESULTS/(name+'.json')).write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':main()
