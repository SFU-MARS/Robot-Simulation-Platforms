"""A1.2 certificate inheritance on frozen scan sequences: BLOCKING, not real time.

Bootstrap is the archived actual-V0 method output, never the reference J.
The one-time conversion to the monotone rounded upper operator is timed.
References are independent evaluators. Additions skip max sweeps only after
checking the old certificate and pointwise ell_new <= ell_old. Deletions
recertify; an unchanged problem reuses its whole field.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor, as_completed
import json
from pathlib import Path
from time import perf_counter
import numpy as np
from numba import set_num_threads

from benchmarks.a12_observation import OUT as BASE, SELECTED, SETTINGS, setup, signature, model_query, checked_query
from benchmarks.a12_warm_update import baseline_fields, clamp
from benchmarks.a_theory_validation import sha, digest_array, write_json, comparison
from benchmarks.a_scenarios import load_profile
from fast_brt.certificate_reuse import CertificateOperator
from fast_brt.initializer_certificate import UpwardInitializer
from fast_brt.theory_reference import MonotoneReference

OUT=BASE.parent/'a12_certificate_reuse'
EXPERIMENT=dict(settings=SETTINGS,min_dense_fraction=.1,max_dense_fraction=.5,
    lower_anchor='-max(1, 2*(map_resolution + footprint_radius)/length_unit); fixed per case',
    initialization='archived actual-V0 method W; original startup inherited; conversion measured separately',
    arithmetic='positive shifted weighted sum with upward rounding; same real stored-coefficient stencil',
    scope='BLOCKING frozen-snapshot replay, no controller/deadline/asynchronous publication; not real time',
    deletion='last geometry -> first geometry; synthetic control, forced recertification')


def warmup():
    op=MonotoneReference((5,5,3,8),.2,.2,np.linspace(-np.pi,np.pi,8,endpoint=False),np.linspace(.125,1,3),a_max=1.25)
    c=CertificateOperator(op,-2.);ell=np.ones(op.shape);U=ell.copy();U[2,2]=0
    c.solve(U,ell,phase='max',budget=2,dense_fraction=1.)
    c.solve(ell,ell,budget=2)


def evaluate(W,ell,J,low,op,c,g,query):
    mask=np.ones(op.shape,bool);mask[[0,-1]]=False;mask[:,[0,-1]]=False
    cmp=comparison(W,J,mask);cert=c.check(W,ell)
    residual=float(np.max(abs(op.step_numpy(W,ell)-W)))
    bracket=float(np.max(abs(J-low)[mask]));q=checked_query(g,W,query);qr=checked_query(g,J,query)
    checks=dict(certificate=cert['certified'],residual=residual<=SETTINGS['residual'],
        value=cmp['max_abs']<=SETTINGS['max_abs'],signs=cmp['miss']==cmp['extra']==0,
        bracket=bracket<=SETTINGS['bracket'],upper_bound=bool(np.max((low-W)[mask])<=1e-12),
        terminal_bound=bool(np.all(W<=ell)),query=abs(q-qr)<=SETTINGS['max_abs'] and (q<0)==(qr<0))
    return dict(passed=all(checks.values()),checks=checks,comparison=cmp,certificate=cert,
        residual_F=residual,reference_bracket=bracket,query=dict(value=q,reference=qr,error=abs(q-qr)),
        legacy_outward_check=UpwardInitializer(W,ell,op).check())


def run_case(task):
    name,out,protocol,stage=task;out=Path(out);set_num_threads(1)
    tick=perf_counter();warmup();jit=perf_counter()-tick
    _,case,profile,_,g,op,meta=setup(name)
    lower=-max(1.,2*(profile.map.resolution+profile.footprint_radius)/profile.units.length)
    c=CertificateOperator(op,lower)
    trace=json.loads((BASE/(name+'_trace.json')).read_text())
    assert trace['complete'] and trace['all_passed']
    snapshots=[(r,r,f'e{r["event"]:02d}',False) for r in trace['events']]
    snapshots.append((trace['events'][-1],trace['events'][0],'deletion',True))
    previous=old_ell=None;fields={};rows=[]
    with np.load(BASE/(name+'_slices.npz')) as slices:
        for row,target,tag,deletion in snapshots:
            plane=slices['ell_'+str(target['event'])]
            ell=np.broadcast_to(plane[:,:,None,None],op.shape).copy()
            assert digest_array(ell)==target['ell_sha256']
            (archived,J,low),info=baseline_fields(name,target)
            query=model_query(profile,np.array(row['state_physical']))
            key=target['problem_sha256'];prefix=out/(name+'_'+tag+'_'+stage)
            base=dict(tag=tag,problem_sha256=key,time_s=None if deletion else row['time_s'],
                synthetic_deletion=deletion,ell_sha256=digest_array(ell),lower_anchor=lower)
            action=('bootstrap_conversion' if previous is None else
                    'exact_field_reuse' if key in fields and not deletion else
                    'inherit_additions' if np.all(ell<=old_ell) and not deletion else 'recertify')
            base['action']=action
            if previous is None:base['original_actual_v0_seconds_inherited']=target['method_seconds']
            seed=archived if previous is None else previous
            identity=dict(protocol=protocol['signature'],seed=digest_array(seed),ell=digest_array(ell),action=action)
            tick=perf_counter()
            if prefix.with_suffix('.json').exists():
                saved=json.loads(prefix.with_suffix('.json').read_text())
                assert saved['identity']==identity and saved['passed']
                assert sha(prefix.with_suffix('.npz'))==saved['arrays_sha256']
                with np.load(prefix.with_suffix('.npz')) as z:W=z['W']
                base=saved
            else:
                if action=='exact_field_reuse':
                    W=fields[key];stats=dict(seconds=perf_counter()-tick,max_sweeps=0)
                else:
                    if action=='inherit_additions':
                        B,up=c.inherit_additions(previous,old_ell,ell)
                        up['sweeps']=0;up['evaluations']=0
                    else:
                        B,up=c.solve(clamp(seed,ell),ell,phase='max',budget=SETTINGS['max_sweeps'],
                                     sparse=stage=='sparse',dense_fraction=EXPERIMENT['max_dense_fraction'])
                    if not up['certified']:raise RuntimeError('initializer certificate failed: '+str(prefix))
                    W,down=c.solve(B,ell,phase='min',budget=SETTINGS['max_sweeps'],tol=SETTINGS['method_tolerance'],
                                   sparse=stage=='sparse',dense_fraction=EXPERIMENT['min_dense_fraction'])
                    stats=dict(max=up,min=down,seconds=perf_counter()-tick,max_sweeps=up['sweeps'])
                    if not down['converged']:raise RuntimeError('min iteration failed: '+str(prefix))
                audit=evaluate(W,ell,J,low,op,c,g,query)
                # Optional full-stage counterpart is an execution-equivalence check.
                full_prefix=out/(name+'_'+tag+'_full')
                if stage=='sparse' and full_prefix.with_suffix('.json').exists():
                    full=json.loads(full_prefix.with_suffix('.json').read_text())
                    assert full['identity']==identity and full['passed']
                    assert sha(full_prefix.with_suffix('.npz'))==full['arrays_sha256']
                    with np.load(full_prefix.with_suffix('.npz')) as z:
                        audit['checks']['full_sparse_bitwise']=bool(np.array_equal(W,z['W']))
                    audit['passed']=all(audit['checks'].values())
                np.savez_compressed(prefix.with_suffix('.npz'),W=W)
                base.update(identity=identity,stats=stats,**audit,W_sha256=digest_array(W),
                            arrays_sha256=sha(prefix.with_suffix('.npz')))
                write_json(prefix.with_suffix('.json'),base)
            if not base['passed']:raise RuntimeError('acceptance failed: '+str(prefix))
            fields[key]=W;previous=W;old_ell=ell;rows.append(base)
            print(name,tag,action,'PASS',base['passed'],'seconds',round(base['stats']['seconds'],3),
                  'max sweeps',base['stats']['max_sweeps'],'maxabs',base['comparison']['max_abs'],flush=True)
            result=dict(case=name,stage=stage,protocol_signature=protocol['signature'],events=rows,grid=meta,
                        jit_seconds=jit,complete=False,all_passed=all(r['passed'] for r in rows),scope=EXPERIMENT['scope'])
            write_json(out/(name+'_'+stage+'_trace.json'),result)
    result['complete']=True;write_json(out/(name+'_'+stage+'_trace.json'),result)
    return result


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',type=Path,default=OUT);ap.add_argument('--stage',choices=['full','sparse'],default='sparse')
    ap.add_argument('--cases',nargs='+',choices=SELECTED,default=SELECTED);ap.add_argument('--workers',type=int,default=2)
    args=ap.parse_args();args.out.mkdir(parents=True,exist_ok=True)
    baseline=json.loads((BASE/'protocol.json').read_text());assert json.loads((BASE/'acceptance.json').read_text())['all_passed']
    assert all(sha(p)==v for p,v in baseline['source_sha256'].items())
    assert all(sha(Path('..')/load_profile(r).base_value)==v for r,v in baseline['assets'].items())
    sources=[Path(__file__),Path('benchmarks/a12_warm_update.py'),Path('../fast-brt/fast_brt/certificate_reuse.py'),
             Path('../fast-brt/fast_brt/sparse_update.py'),Path('../fast-brt/fast_brt/upper_envelope.py')]
    inputs=[BASE/'protocol.json',BASE/'acceptance.json']
    for name in SELECTED:
        inputs += [BASE/(name+'_trace.json'),BASE/(name+'_slices.npz')]
        inputs += [p for p in BASE.glob(name+'_*.json') if 'info' in json.loads(p.read_text())]
    protocol=dict(date='2026-12-25',experiment=EXPERIMENT,source_sha256={str(p):sha(p) for p in sources},
                  base_source_sha256=baseline['source_sha256'],assets=baseline['assets'],
                  input_sha256={str(p):sha(p) for p in inputs})
    protocol['signature']=signature(protocol);p=args.out/'protocol.json'
    if p.exists():assert json.loads(p.read_text())==protocol,'source/input changed; use a fresh output directory'
    write_json(p,protocol)
    write_json(args.out/(args.stage+'_execution.json'),dict(workers=args.workers,cases=args.cases,scope=EXPERIMENT['scope']))
    completed=[]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        jobs={pool.submit(run_case,(n,str(args.out),protocol,args.stage)):n for n in args.cases}
        for job in as_completed(jobs):
            try:completed.append(job.result())
            except Exception as e:
                print('FAILED',jobs[job],repr(e),flush=True)
                write_json(args.out/(jobs[job]+'_'+args.stage+'_failure.json'),dict(error=repr(e)))
            write_json(args.out/(args.stage+'_summary.json'),dict(requested=len(args.cases),completed=len(completed),
                all_passed=len(completed)==len(args.cases) and all(r['all_passed'] for r in completed),cases=completed))
    if len(completed)!=len(args.cases):raise SystemExit('Incomplete or failed; inspect saved failures')


if __name__=='__main__':main()
