"""A1.2 fixed-snapshot warm-start/cold/sparse comparison; BLOCKING, not real time.

First run --stage full; then --stage sparse on the same directory. The first
field comes from the frozen actual-V0 method, never from a reference. Every
later warm initializer comes from this arm's own previous output. References
are loaded only for evaluation. A reverse geometry control tests deletion;
it is not an additional LiDAR observation or a moving-obstacle experiment.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
from pathlib import Path
from time import perf_counter

import numpy as np
from numba import set_num_threads

from benchmarks.a12_observation import (OUT as BASE, SELECTED, SETTINGS, setup,
                                       signature, checked_query, model_query)
from benchmarks.a_theory_validation import sha, digest_array, write_json, comparison
from benchmarks.a_scenarios import scene, load_profile
from nav_core.mapping import OccupancyGrid, OCCUPIED
from nav_core.mapping.collision import occupied_cell_level
from nav_core.mapping.reuse import OccupiedLevelCache
from fast_brt.initializer_certificate import UpwardInitializer
from fast_brt.sparse_update import solve_sparse
from fast_brt.theory_reference import MonotoneReference

OUT = BASE.parent/'a12_warm_update'
EXPERIMENT = dict(settings=SETTINGS, batch_sweeps=1, max_dense_fraction=.5,
                  min_dense_fraction=.1, deletion_control='last observed geometry -> first; force warm solve',
                  initialization='validated actual-V0 method field from step 1; first-frame cost inherited',
                  execution='BLOCKING fixed-snapshot replay; no deadlines/controller/async; not real-time')


class MaskGrid:
    def __init__(self, grid, mask):
        self.origin, self.res = grid.origin, grid.res
        self._state = np.where(mask, OCCUPIED, 0).astype(np.int8)

    def state(self):
        return self._state


def warmup():
    start=perf_counter()
    op=MonotoneReference((5,5,3,8),.2,.2,np.linspace(-np.pi,np.pi,8,endpoint=False),
                         np.linspace(.125,1,3),a_max=1.25)
    ell=np.ones(op.shape);U=ell.copy();U[2,2]=0
    UpwardInitializer(U,ell,op).advance(2)
    op.solve(U,ell,budget=2)
    for phase in ['max','min']:solve_sparse(U,ell,op,phase=phase,budget=2)
    return perf_counter()-start


def clamp(initial, ell):
    U=np.minimum(initial,ell)
    U[[0,-1]]=ell[[0,-1]];U[:,[0,-1]]=ell[:,[0,-1]]
    return U


def full(initial, ell, op):
    start=perf_counter();up=UpwardInitializer(initial,ell,op);check=up.check()
    for budget in [1,8,32,128,512,2048,8192,SETTINGS['max_sweeps']]:
        if check['certified']:break
        check=up.advance(budget-up.sweeps)
    max_seconds=perf_counter()-start
    if not check['certified']:raise RuntimeError('full warm initializer certificate failed')
    B=up.value
    W,down=op.solve(B,ell,mode='full_g',tol=SETTINGS['method_tolerance'],budget=SETTINGS['max_sweeps'])
    count=(op.shape[0]-2)*(op.shape[1]-2)*op.shape[2]*op.shape[3]
    return B,W,dict(max=dict(**check,seconds=max_seconds,sweeps=up.sweeps,evaluations=up.sweeps*count),
                    min=down,seconds=perf_counter()-start)


def sparse(initial, ell, op):
    start=perf_counter()
    B,up=solve_sparse(initial,ell,op,phase='max',budget=SETTINGS['max_sweeps'],
                      batch_sweeps=EXPERIMENT['batch_sweeps'],dense_fraction=EXPERIMENT['max_dense_fraction'])
    if not up['certified']:raise RuntimeError('sparse warm initializer certificate failed')
    W,down=solve_sparse(B,ell,op,phase='min',budget=SETTINGS['max_sweeps'],tol=SETTINGS['method_tolerance'],
                        batch_sweeps=EXPERIMENT['batch_sweeps'],dense_fraction=EXPERIMENT['min_dense_fraction'])
    return B,W,dict(max=up,min=down,seconds=perf_counter()-start)


def evaluate(B,W,J,low,ell,op,g,query):
    mask=np.ones(op.shape,bool);mask[[0,-1]]=False;mask[:,[0,-1]]=False
    cmp=comparison(W,J,mask);residual=float(np.max(abs(op.step_numpy(W,ell)-W)[mask]))
    bracket=float(np.max(abs(J-low)[mask]));q=checked_query(g,W,query);qr=checked_query(g,J,query)
    cert=UpwardInitializer(B,ell,op).check()
    checks=dict(certificate=cert['certified'],full_residual=residual<=SETTINGS['residual'],
                matched_value=cmp['max_abs']<=SETTINGS['max_abs'],signs=cmp['miss']==cmp['extra']==0,
                bracket=bracket<=SETTINGS['bracket'],initializer_order=bool(np.max((low-B)[mask])<=1e-12),
                terminal_bound=bool(np.all(W<=ell)),query=abs(q-qr)<=SETTINGS['max_abs'] and (q<0)==(qr<0))
    return dict(passed=all(checks.values()),checks=checks,comparison=cmp,residual=residual,
                reference_bracket=bracket,query=dict(value=q,reference=qr,error=abs(q-qr)),certificate=cert)


def baseline_fields(name,row):
    prefix=BASE/(name+'_'+row['problem_sha256'][:16])
    info=json.loads(prefix.with_suffix('.json').read_text())
    assert info['key']==row['problem_sha256'] and info['info']['passed']
    assert sha(prefix.with_suffix('.npz'))==info['arrays_sha256']
    with np.load(prefix.with_suffix('.npz')) as z:arrays=tuple(z[k] for k in ['W','J','lower'])
    return arrays,info


def calculate(prefix, initial, ell, op, g, query, J, low, protocol, method, expected=None):
    identity=dict(protocol=protocol['signature'],initial=digest_array(initial),ell=digest_array(ell),method=method)
    path=prefix.with_suffix('.json')
    if path.exists():
        info=json.loads(path.read_text());assert info['identity']==identity
        assert info['passed'] and sha(prefix.with_suffix('.npz'))==info['arrays_sha256']
        with np.load(prefix.with_suffix('.npz')) as z:B,W=z['B'],z['W']
        return B,W,info
    begin=perf_counter();B,W,stats=(sparse if method=='sparse' else full)(initial,ell,op)
    stats['wrapper_seconds']=perf_counter()-begin
    audit_begin=perf_counter();check=evaluate(B,W,J,low,ell,op,g,query)
    check['checks']['min_converged']=stats['min']['converged']
    if expected is not None:
        full_B,full_W=expected
        check['checks']['bitwise_B']=bool(np.array_equal(B,full_B))
        check['checks']['bitwise_W']=bool(np.array_equal(W,full_W))
    check['passed']=all(check['checks'].values())
    stats['audit_seconds']=perf_counter()-audit_begin
    info=dict(identity=identity,**check,stats=stats,B_sha256=digest_array(B),W_sha256=digest_array(W))
    np.savez_compressed(prefix.with_suffix('.npz'),B=B,W=W)
    info['arrays_sha256']=sha(prefix.with_suffix('.npz'));write_json(path,info)
    print(prefix.name,'PASS',info['passed'],'max/min seconds',round(stats['max']['seconds'],3),
          round(stats['min']['seconds'],3),'max/min sweeps',stats['max']['sweeps'],stats['min']['sweeps'],flush=True)
    if not info['passed']:raise RuntimeError('acceptance failed: '+str(path))
    return B,W,info


def run_case(task):
    name,out,protocol,stage=task;out=Path(out);set_num_threads(1);jit=warmup()
    _,case,profile,_,g,op,meta=setup(name)
    trace=json.loads((BASE/(name+'_trace.json')).read_text());assert trace['complete'] and trace['all_passed']
    spec=scene(case);grid=OccupancyGrid(*spec['grid'],profile.map.resolution)
    x,y=np.meshgrid(*g.axes()[:2],indexing='ij');xy=np.stack((x,y),-1)*profile.units.length
    cache=OccupiedLevelCache();fields={};previous=None;rows=[]
    snapshots=[dict(row=r,slice=r['event'],tag=f'e{r["event"]:02d}',synthetic=False) for r in trace['events']]
    snapshots.append(dict(row=trace['events'][-1],slice=0,tag='deletion',synthetic=True))
    with np.load(BASE/(name+'_slices.npz')) as z:
        for item in snapshots:
            row=item['row'];tag=item['tag'];s=item['slice'];synthetic=item['synthetic']
            target_row=trace['events'][0] if synthetic else row
            sensed=MaskGrid(grid,z['occ_'+str(s)])
            begin=perf_counter();plane,geometry=cache.update(sensed,xy,profile.footprint_radius)
            geometry_seconds=perf_counter()-begin
            # Full reconstruction is an evaluator, never the cache result.
            begin=perf_counter();rebuilt=occupied_cell_level(sensed,xy,profile.footprint_radius)
            rebuild_seconds=perf_counter()-begin
            assert np.array_equal(plane,rebuilt) and np.array_equal(plane/profile.units.length,z['ell_'+str(s)])
            ell=np.broadcast_to(plane[:,:,None,None]/profile.units.length,op.shape).copy()
            assert digest_array(ell)==target_row['ell_sha256']
            query=model_query(profile,np.array(row['state_physical']));key=target_row['problem_sha256']
            (archived,J,low),baseline=baseline_fields(name,target_row)
            base=dict(tag=tag,time_s=None if synthetic else row['time_s'],synthetic_deletion=synthetic,
                      problem_sha256=key,geometry=geometry,geometry_seconds=geometry_seconds,
                      geometry_rebuild_seconds=rebuild_seconds,geometry_bitwise_equal=True,
                      archived_cached_v0_seconds=target_row['method_seconds'] if not target_row['reused'] else None)
            if previous is None:
                # Method output W, NOT J. The actual cached-V0 lineage is frozen and hashed.
                W=archived.copy();fields[key]=W
                base.update(action='bootstrap_actual_v0',passed=True,method_seconds_inherited=target_row['method_seconds'])
            elif key in fields and not synthetic:
                W=fields[key];base.update(action='exact_field_reuse',passed=True)
                assert abs(checked_query(g,W,query)-checked_query(g,J,query))<=SETTINGS['max_abs']
            else:
                initial=clamp(previous,ell);prefix=out/(name+'_'+tag+'_warm_'+stage)
                expected=None
                if stage=='sparse':
                    full_prefix=out/(name+'_'+tag+'_warm_full')
                    saved=json.loads(full_prefix.with_suffix('.json').read_text())
                    assert saved['passed'] and saved['identity']['initial']==digest_array(initial)
                    assert sha(full_prefix.with_suffix('.npz'))==saved['arrays_sha256']
                    with np.load(full_prefix.with_suffix('.npz')) as full_arrays:expected=(full_arrays['B'],full_arrays['W'])
                B,W,info=calculate(prefix,initial,ell,op,g,query,J,low,protocol,
                                   'sparse' if stage=='sparse' else 'full',expected)
                base.update(action='warm_update',passed=info['passed'],warm=info)
                fields[key]=W
                del B
            if stage=='full':
                # Equal method tolerance, not the tighter saved reference tolerance.
                cold_prefix=out/(name+'_'+key[:16]+'_cold')
                _,_,cold=calculate(cold_prefix,ell,ell,op,g,query,J,low,protocol,'cold')
                base['cold']=cold
            q=checked_query(g,W,query);qr=checked_query(g,J,query)
            base['current_query']=dict(value=q,reference=qr,error=abs(q-qr))
            base['passed']=base['passed'] and abs(q-qr)<=SETTINGS['max_abs'] and (q<0)==(qr<0)
            if not base['passed']:raise RuntimeError('current query failed: '+name+' '+tag)
            previous=W;rows.append(base)
            result=dict(case=name,stage=stage,protocol_signature=protocol['signature'],events=rows,
                        complete=False,all_passed=all(r['passed'] for r in rows),jit_warmup_seconds=jit,
                        scope=EXPERIMENT['execution'],grid=meta)
            write_json(out/(name+'_'+stage+'.json'),result)
    result['complete']=True;write_json(out/(name+'_'+stage+'.json'),result)
    return result


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--out',type=Path,default=OUT)
    ap.add_argument('--stage',choices=['full','sparse'],required=True)
    ap.add_argument('--workers',type=int,default=2);ap.add_argument('--cases',nargs='+',choices=SELECTED,default=SELECTED)
    args=ap.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    a=json.loads((BASE/'acceptance.json').read_text());assert a['all_passed']
    base_protocol=json.loads((BASE/'protocol.json').read_text())
    assert all(sha(p)==v for p,v in base_protocol['source_sha256'].items())
    assert all(sha(Path('..')/load_profile(r).base_value)==v for r,v in base_protocol['assets'].items())
    paths=[Path(__file__),Path('nav_core/mapping/reuse.py'),Path('../fast-brt/fast_brt/sparse_update.py')]
    source={str(p):sha(p) for p in paths}
    inputs=[BASE/'protocol.json',BASE/'acceptance.json']
    for name in SELECTED:
        inputs += [BASE/(name+'_trace.json'),BASE/(name+'_slices.npz')]
        inputs += [p for p in BASE.glob(name+'_*.json') if 'info' in json.loads(p.read_text())]
    protocol=dict(date='2026-12-25',experiment=EXPERIMENT,source_sha256=source,
                  base_source_sha256=base_protocol['source_sha256'],base_assets=base_protocol['assets'],
                  input_sha256={str(p):sha(p) for p in inputs})
    protocol['signature']=signature(protocol);p=args.out/'protocol.json'
    if p.exists():assert json.loads(p.read_text())==protocol,'source/input changed: use a fresh output directory'
    write_json(p,protocol)
    write_json(args.out/(args.stage+'_execution.json'),dict(workers=args.workers,cases=args.cases,numba_threads_per_worker=1,
               scope=EXPERIMENT['execution']))
    rows=[]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        jobs={pool.submit(run_case,(name,str(args.out),protocol,args.stage)):name for name in args.cases}
        for job in as_completed(jobs):
            try:rows.append(job.result())
            except Exception as e:
                write_json(args.out/(jobs[job]+'_'+args.stage+'_failure.json'),dict(error=repr(e)))
                print('FAILED',jobs[job],repr(e),flush=True)
            write_json(args.out/(args.stage+'_summary.json'),dict(completed=len(rows),requested=len(args.cases),
                         all_passed=len(rows)==len(args.cases) and all(r['all_passed'] for r in rows),cases=rows))
    if len(rows)!=len(args.cases) or not all(r['all_passed'] for r in rows):raise SystemExit('Incomplete or failed; inspect saved failures')


if __name__=='__main__':main()
