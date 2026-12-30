"""Fixed-grid feedback pilot. Diagnostic only, never output robot commands."""
from argparse import ArgumentParser
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from dataclasses import replace
from pathlib import Path
from time import perf_counter, sleep

import numpy as np

from benchmarks import a12_motion as motion, a12_methods as methods, a12_native as native
from benchmarks.a12_async import LatestWorker, Publication, query_status
from benchmarks.a12_gradient import compare
from benchmarks.a12_methods_audit import residual
from benchmarks.a12_native import obs
from benchmarks.a_theory_validation import write_json, digest_array, sha
from nav_core.nominal import make_nominal


def propagate(p,world,x,u,ms):
    # Check the swept disk at <=1 ms. Bound the unobserved distance between samples.
    points=np.array([p.model.step(x,u,t/1000) for t in range(ms+1)])
    gap=float(world.distance(points[:,:2]).min()-p.footprint_radius)
    limit=p.model.v if len(x)==3 else p.model.v_max
    flag='collision' if gap<=0 else 'uncertain' if gap<=limit*.0005 else None
    return points[-1],gap,flag


def drive(gpu,case,g,c,p,cfg,gate,law,live,*,phase_ms=40,solver=None,audit_cache=None,
          sensor_type=motion.Motion,prepare_motion=False,precompute_hold=False):
    contract=obs.signature(dict(grid=obs.contract(g,c.op,p.units.length),
        coefficients={k:digest_array(v) for k,v in native.coefficients(c).items()}))
    sensor=sensor_type(g,p,case,contract)
    world=obs.scene(case)['w']
    planner=make_nominal(p,'pursuit')
    goal=np.array(case['goal'])
    radius=cfg['robots'][p.name]['goal_radius']
    x=sensor.start.copy()
    cmd=np.zeros(p.model.n_control)
    sensor.captures[0]=x.copy()
    first=sensor.observe(0,perf_counter())
    def solve(prev,snap):
        if prev and prev.snapshot.key==snap.key:
            return prev.field,dict(action='reuse')
        if solver is not None:
            return solver(prev,snap,sensor)
        ell=np.broadcast_to(snap.plane[:,:,None,None],c.op.shape).copy()
        seed=methods.clamp(prev.field,ell) if prev else ell
        w,stats=methods.phase(gpu,c,seed,ell,4,methods.TOL,methods.FRACTION)
        return w,dict(action='previous' if prev else 'E',**stats)
    def submit(i,t):
        snap=sensor.observe(i,t)
        worker.submit(snap)
        return snap
    w,boot=solve(None,first)
    compare(gate,g,w,x,cmd)
    end=int(cfg['t_max']*1000)
    ticks=motion.ol.events(end//100,phase_ms)+[(end,0,end//100)]
    t0=perf_counter()
    pub=initial=Publication(replace(first,observed=t0),w,t0)
    worker=LatestWorker(solve,initial) if live else None
    pubs=[pub]
    jobs=[]
    rows=[]
    last=0
    gap=np.inf
    reason='timeout'
    try:
        with ThreadPoolExecutor(max_workers=1) as pool:
            held = None
            for tick_idx,(ms,query,i) in enumerate(ticks):
                target=t0+ms/1000
                # For the pipeline ablation compute deterministic motion under the
                # held command before sleeping. No scan or decision runs early.
                if live and not prepare_motion:
                    sleep(max(0.,target-perf_counter()))
                if held is None:
                    x,d,flag=propagate(p,world,x,cmd,ms-last)
                else:
                    assert query and held[0]==ms
                    x,d,flag=held[1]
                    held=None
                if live and prepare_motion and precompute_hold and not query and ms<end:
                    # The next event after a scan is a control tick. Its incoming
                    # trajectory has a known held input. Do not expose it to sensing.
                    t_next,is_control,_=ticks[tick_idx+1]
                    assert is_control
                    held=(t_next,propagate(p,world,x,cmd,t_next-ms))
                if live and prepare_motion:
                    sleep(max(0.,target-perf_counter()))
                last=ms
                gap=min(gap,d)
                if flag or np.linalg.norm(x[:2]-goal)<=radius:
                    reason=flag or 'reach'
                    break
                if ms==end:
                    break
                if not query:
                    sensor.captures[i]=x.copy()
                    if live:
                        task=pool.submit(submit,i,target)
                    else:
                        snap=sensor.observe(i,perf_counter())
                        v,s=solve(pub,snap)
                        jobs.append(dict(stats=s))
                        pub=Publication(snap,v,perf_counter())
                        pubs.append(pub)
                    continue
                status='available'
                if live:
                    snap=initial.snapshot if not i else task.result() if task.done() else None
                    pub,backlog=worker.latest()
                    status=query_status(pub,snap,perf_counter(),.1) if snap else 'mapping_pending'
                row=dict(ms=ms,state=x.tolist(),source=pub.snapshot.tag,scan=i)
                if status=='available':
                    u=np.atleast_1d(planner.control(x,goal))
                    try:
                        result=compare(gate,g,pub.field,x,u)
                    except ValueError as exc:
                        if 'outside' not in str(exc):
                            raise
                        status='out_of_grid'
                    else:
                        row.update(nominal=u.tolist(),decision=result)
                        if result[law] is None:
                            status='infeasible'
                        else:
                            cmd=np.array(result[law]['command'])
                if live:
                    now=perf_counter()
                    row.update(age=now-pub.snapshot.observed,response=now-target,backlog=backlog)
                    if status=='available' and (row['age']>.1 or row['response']>.05):
                        status='late'
                rows.append(dict(**row,status=status))
                if status!='available':
                    reason=status
                    break
            if live and len(sensor.captures)>1:
                task.result()
    finally:
        if live:
            worker.close()
            jobs=worker.jobs
            pubs+=worker.results
    print(case['id'],live,law,reason,ms,len(pubs),gap,flush=True)
    # Reconstruct maps and check all published fields after stopping the clock.
    slow=motion.ol.Sensor(g,p,case,contract)
    slow.state=lambda t:sensor.captures[round(t*10)]
    for k,(s,stats) in enumerate(sensor.scans):
        assert slow.observe(k,0.).key==s.key
        assert slow.scans[-1][1]['map_hash']==stats['map_hash']
    checks=[]
    old=None
    for pub in pubs:
        if old==pub.snapshot.key:
            assert digest_array(pub.field)==checks[-1]['hash']
            continue
        old=pub.snapshot.key
        key=(pub.snapshot.key,digest_array(pub.field))
        if audit_cache is not None and key in audit_cache:
            checks.append(dict(audit_cache[key],source=pub.snapshot.tag))
            continue
        ell,j,lo=motion.full(gpu,c,pub.snapshot.plane)
        data=residual(c.op,pub.field,ell,j)
        width=float(np.max(abs(j-lo)))
        checks.append(dict(source=pub.snapshot.tag,hash=key[1],width=width,**data))
        if audit_cache is not None:
            audit_cache[key]=checks[-1]
    summary=dict(case=case['id'],law=law,live=live,outcome=reason,ms=ms,gap=gap,queries=len(rows),
                 available=sum(r['status']=='available' for r in rows),scans=len(sensor.scans),
                 solves=len(checks),goal_distance=float(np.linalg.norm(x[:2]-goal)),
                 max_abs=max(q['max_abs'] for q in checks),width=max(q['width'] for q in checks),
                 full=max(q['full'] for q in checks),sign=sum(q['miss_closed']+q['extra_closed'] for q in checks))
    return dict(summary=summary,boot=boot,scans=[r for _,r in sensor.scans],jobs=jobs,
                queries=rows,checks=checks,final=x.tolist())


def main(args):
    args.out.mkdir(exist_ok=False)
    gpu=methods.CudaJacobi(args.library)
    data=obs.load()
    cfg=deepcopy(data['study'])
    cfg['safety']['unknown']='free'
    for live in (True,False):
        for name in obs.SELECTED:
            case=next(r for r in data['cases'] if r['id']==name)
            g,c,p,_=native.grid(name)
            kind,kw=obs.options(cfg,p.name,'M4')
            _,_,v0=obs.worker_inputs(p.name,p.sensor.range)
            for law in ('step','gradient'):
                gate=obs.make_filter(p,kind,v0,**kw)
                try:
                    run=drive(gpu,case,g,c,p,cfg,gate,law,live)
                    write_json(args.out/f'{name}_{law}_{int(live)}.json',
                               dict(**run,source=sha(__file__),library=sha(args.library)))
                finally:
                    gate.close()


if __name__=='__main__':
    parser=ArgumentParser()
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--library',type=Path,required=True)
    main(parser.parse_args())
