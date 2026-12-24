"""All 32 frozen A1 cases: actual V0 -> upward certificate -> full G.

Same represented geometry/grid/boundary as theory_validation and v0_reuse.
No runtime deadline, detection or spatial active-set restriction. References
are computed only after the method's certified initializer and G solve.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
from pathlib import Path
from time import perf_counter
import numpy as np
from numba import set_num_threads
from benchmarks.a_scenarios import load_profile, MANIFEST
from benchmarks.a_theory_validation import comparison, digest_array, sha, write_json
from benchmarks.a_v0_reuse import problem
from benchmarks.run import worker_inputs
from fast_brt.corner_numba import grid_min_value
from fast_brt.initializer_certificate import UpwardInitializer

OUT=Path('benchmarks/results/experiment_a/a1_initializer_certificate')
BASE=Path('benchmarks/results/experiment_a/theory_validation')
REUSE=Path('benchmarks/results/experiment_a/v0_reuse')


def evaluate(task):
    name,settings,source,out=task;set_num_threads(1);start=perf_counter();out=Path(out)
    old=json.loads((BASE/(name+'.json')).read_text())
    previous=json.loads((REUSE/(name+'.json')).read_text())
    profile,_,v0=worker_inputs(old['robot'],load_profile(old['robot']).sensor.range)
    g,faces,ell,op=problem(old,v0)
    raw=grid_min_value(v0,g,faces).reshape(ell.shape)
    U=np.minimum(raw,ell);U[[0,-1]]=ell[[0,-1]];U[:,[0,-1]]=ell[:,[0,-1]]
    assert digest_array(U)==previous['initializer']['U_sha256'], 'actual initializer changed'
    assert digest_array(raw)==previous['initializer']['raw_sha256']
    del raw
    interior=np.ones(ell.shape,bool);interior[[0,-1]]=False;interior[:,[0,-1]]=False
    center=np.asarray(old['case']['focus'])/old['grid']['physical_length_per_model']
    X,Y=np.meshgrid(g.axes()[0]-center[0],g.axes()[1]-center[1],indexing='ij')
    yaw=old['case']['rotation'];width=old['grid']['roi_half_model']
    roi=np.broadcast_to(((abs(X*np.cos(yaw)+Y*np.sin(yaw))<=width)&
                        (abs(-X*np.sin(yaw)+Y*np.cos(yaw))<=width))[:,:,None,None],ell.shape)&interior
    masks=dict(interior=interior,roi=roi)
    projection=UpwardInitializer(U,ell,op)
    trace=[dict(sweeps=0,seconds=0.,**projection.check())]
    print('START',name,'shape',op.shape,'initial violations',trace[-1]['violating_nodes'],flush=True)
    for budget in [1,8,32,128,512,2048,8192,settings['max_sweeps']]:
        if trace[-1]['certified']:break
        cert=projection.advance(budget-projection.sweeps)
        trace.append(dict(sweeps=projection.sweeps,seconds=projection.seconds,**cert))
        write_json(out/(name+'_checkpoint.json'),dict(id=name,stage='upward',trace=trace,source=source))
        print(name,'upward',trace[-1],flush=True)
    B=projection.value.copy();del projection
    result=dict(id=name,robot=old['robot'],world=old['world'],case=old['case'],grid=old['grid'],
        rectangles=old['rectangles'],settings=settings,source=source,
        initializer=dict(U_sha256=digest_array(U),ell_sha256=digest_array(ell),
            actual_reuse_hash_matches=True,face_collapse=previous['initializer']['face_collapse'],
            previous_query_diagnostics=previous['initializer']['by_mask']),
        projection=dict(trace=trace,certified=trace[-1]['certified']),
        scope='Frozen ideal represented rectangles; archived world grid and terminal XY boundary; full interior; actual production V0 query including existing fallback; no detection, online windows or deadlines.')
    if not trace[-1]['certified']:
        result.update(passed=False,reason='strict supersolution certificate not reached',seconds=perf_counter()-start)
        np.savez_compressed(out/(name+'_failure.npz'),U=U,B=B,ell=ell)
        write_json(out/(name+'.json'),result);return result
    assert np.all(B>=U) and np.all(B<=ell)
    np.testing.assert_array_equal(B[[0,-1]],ell[[0,-1]])
    np.testing.assert_array_equal(B[:,[0,-1]],ell[:,[0,-1]])
    correction=(B-U)[interior]
    result['projection'].update(max_correction=float(correction.max()),mean_correction=float(correction.mean()),
        exact_unchanged_fraction=float(np.mean(correction==0)),retained_fraction_1e6=float(np.mean(correction<=1e-6)))
    del correction
    # Complete the method before computing an evaluator.
    W,sw=op.solve(B,ell,mode='full_g',tol=settings['tolerance'],budget=settings['max_sweeps'])
    print(name,'joint update',sw['sweeps'],'rF',sw['residual_F'],flush=True)
    write_json(out/(name+'_checkpoint.json'),dict(id=name,stage='references',projection=result['projection'],joint_update=sw,source=source))
    J,sj=op.solve(ell,ell,mode='full_f',tol=settings['reference_tolerance'],budget=settings['max_sweeps'])
    low=np.full(ell.shape,float(ell.min()));low[[0,-1]]=ell[[0,-1]];low[:,[0,-1]]=ell[:,[0,-1]]
    lower,sl=op.solve(low,ell,mode='full_f',tol=settings['reference_tolerance'],budget=settings['max_sweeps']);del low
    bracket=float(np.max(abs(J-lower)[interior]))
    stats={label:{key:comparison(A,J,m) for key,m in masks.items()} for label,A in [('raw',U),('certified',B),('updated',W)]}
    below=float(np.maximum(lower-B,0)[interior].max())
    idx=np.unravel_index(np.argmax(np.where(interior,J-U,-np.inf)),ell.shape)
    axes=g.axes();state=[float(axes[0][idx[0]]),float(axes[1][idx[1]])]
    if ell.shape[2]>1:state.append(float(axes[2][idx[2]]))
    state.append(float(axes[-1][idx[-1]]))
    result.update(reference=dict(upper=sj,lower=sl,bracket_width=bracket),joint_update=sw,
        comparisons=stats,below_reference_lower_max=below,
        witness=dict(index=list(map(int,idx)),state_model=state,
            U=float(U[idx]),B=float(B[idx]),updated=float(W[idx]),J=float(J[idx])),
        passed=bool(sw['converged'] and sj['converged'] and sl['converged'] and
            sw['residual_F']<=1e-10 and bracket<=1e-8 and
            stats['updated']['interior']['max_abs']<=1e-8 and below<=1e-12),seconds=perf_counter()-start)
    start_state=old['case']['start'];kt=int(np.argmin(abs(np.angle(np.exp(1j*(axes[-1]-start_state[2]))))))
    physical_speeds=np.array(old['grid']['speeds'])*profile.units.length/profile.units.time
    physical_speed=start_state[3] if len(start_state)==4 else profile.model.v
    kv=int(np.argmin(abs(physical_speeds-physical_speed)))
    slices=dict(x=axes[0],y=axes[1],theta=axes[-1],speeds=np.array(old['grid']['speeds']),
                start_indices=np.array([kv,kt]),witness_indices=np.array(idx))
    for label,A in [('U',U),('B',B),('W',W),('J',J),('ell',ell)]:
        slices[label+'_start']=A[:,:,kv,kt]
        slices[label+'_witness']=A[:,:,idx[2],idx[3]]
    np.savez_compressed(out/(name+'.npz'),**slices)
    write_json(out/(name+'.json'),result)
    print('DONE',name,'PASS',result['passed'],'error',stats['updated']['interior']['max_abs'],
          'miss/extra',stats['updated']['interior']['miss'],stats['updated']['interior']['extra'],
          'seconds',result['seconds'],flush=True)
    return result


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--cases',nargs='*');ap.add_argument('--workers',type=int,default=4)
    ap.add_argument('--out',type=Path,default=OUT);args=ap.parse_args()
    names=sorted(p.stem for p in BASE.glob('*_A*.json'))
    if args.cases:
        assert set(args.cases)<=set(names);names=[n for n in names if n in args.cases]
    assert names
    settings=dict(tolerance=1e-11,reference_tolerance=1e-12,max_sweeps=30000)
    files=[Path(__file__),Path('benchmarks/a_v0_reuse.py'),Path('benchmarks/a_theory_validation.py'),
           Path('benchmarks/run.py'),MANIFEST]+[Path('../fast-brt/fast_brt')/f for f in
           ['initializer_certificate.py','upper_envelope.py','theory_reference.py','query.py','corner_numba.py','corner.py']]
    source=dict(date='2026-12-23',code={str(p):sha(p) for p in files},
        assets={r:sha(Path('..')/load_profile(r).base_value) for r in ['burger','qbot_forward']},
        baselines={n:dict(theory=sha(BASE/(n+'.json')),reuse=sha(REUSE/(n+'.json'))) for n in sorted(p.stem for p in BASE.glob('*_A*.json'))})
    args.out.mkdir(parents=True,exist_ok=True);done={};pending=[]
    for name in names:
        dest=args.out/(name+'.json')
        if dest.exists():
            r=json.loads(dest.read_text());assert r['source']==source and r['settings']==settings
            done[name]=r
        else:pending.append(name)
    with ProcessPoolExecutor(args.workers) as pool:
        futures=[pool.submit(evaluate,(name,settings,source,str(args.out))) for name in pending]
        for future in as_completed(futures):
            r=future.result();done[r['id']]=r
            write_json(args.out/'summary.json',dict(completed=len(done),requested=len(names),
                passed=sum(v['passed'] for v in done.values()),settings=settings,cases=[done[k] for k in sorted(done)]))
    write_json(args.out/'summary.json',dict(completed=len(done),requested=len(names),
        passed=sum(v['passed'] for v in done.values()),settings=settings,cases=[done[k] for k in sorted(done)]))


if __name__=='__main__':main()
