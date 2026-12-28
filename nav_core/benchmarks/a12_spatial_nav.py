"""P5. ROS-free fixed-clock M4 boot, GPU Previous updates, stop on unavailable fields."""
from argparse import ArgumentParser
from copy import deepcopy
from pathlib import Path
from time import perf_counter

import numpy as np
from benchmarks import a12_nav_pilot as pilot
from benchmarks.a12_native import obs,grid
from benchmarks.a_theory_validation import sha,write_json
from fast_brt.a12_placement import Placement
from fast_brt.a12_frontier import FullFrontier
from fast_brt.certificate_reuse import CertificateOperator


def trial(name,phase,cfg,case,v0,g,c,p,gate,library,gpu,cache):
    # Fixed table domain for the numerical initializer, as in §9.1.
    bound=min(c.lower,min(0.,float(v0.data.min()))-v0.l_ref/2-1.)
    numerical=CertificateOperator(c.op,bound)
    seed=np.zeros(c.op.shape)
    with FullFrontier(library,numerical,seed,policy='spatial') as s, Placement(s,g,v0) as table:
        def run(prev,snap,sensor):
            start=perf_counter()
            n=0
            if prev is None:
                # Only bootstrap reads the private map, before starting either thread.
                faces=gate.scene(np.array(snap.state),sensor.occ).faces
                n=len(faces)
                if n:
                    table.place(faces)
                else:
                    from fast_brt.a12_placement import terminal_start
                    terminal_start(s)
            _,w,stats=s.update(snap.plane)
            action='previous' if prev else ('M4' if n else 'E')
            return w,dict(**stats,action=action,faces=n,wall=perf_counter()-start)
        record=pilot.drive(gpu,case,g,c,p,cfg,gate,'step',phase is not None,
                           phase_ms=40 if phase is None else phase,solver=run,audit_cache=cache)
    for q in record['checks']:
        assert q['max_abs']<=1e-8 and q['width']<=1e-8 and q['full']<=1e-10
        assert not any(q[k] for k in ('miss','extra','miss_closed','extra_closed','boundary','cap'))
    for q in record['queries']:
        if phase is not None:
            assert q['backlog']<=2
            if q['status']=='available':
                assert q['age']<=.1 and q['response']<=.05
    jobs=[r['latency_s']*1e3 for r in record['jobs'] if r.get('status')=='published'
          and r['stats']['action']!='reuse']
    record['summary'].update(phase=phase,initial=record['boot']['action'],
        changed_publications=len(jobs),max_ms=max(jobs,default=None),
        median_ms=float(np.median(jobs)) if jobs else None,
        max_backlog=max((q.get('backlog',0) for q in record['queries']),default=0))
    return record


def main(library,full,out,only=None,archive=None,blocking_only=False):
    if not __debug__:
        raise RuntimeError('enable assertions')
    out.mkdir(exist_ok=False)
    data=obs.load()
    cfg=deepcopy(data['study'])
    cfg['safety']['unknown']='free'
    gpu=pilot.methods.CudaJacobi(full)
    sources={str(f):sha(f) for f in (Path(__file__),Path(pilot.__file__),library,full)}
    summary={}
    for name in obs.SELECTED:
        if only and name!=only:
            continue
        case=next(r for r in data['cases'] if r['id']==name)
        g,c,p,_=grid(name)
        _,_,v0=obs.worker_inputs(p.name,p.sensor.range)
        cache={}
        if archive:
            # Cache only numerical audits with the identical problem key and field hash.
            # Never supply a value, decision, trajectory or timing to the live run.
            from benchmarks.a12_native import read
            file=archive/(name+'_step_0.json')
            sources[str(file)]=sha(file)
            prior=read(file)
            for check in prior['checks']:
                index=int(check['source'][1:])
                cache[prior['scans'][index]['key'],check['hash']]=check
        cached=set(cache)
        # Reverse order for the second run. Warm bootstrap occurs before the clock.
        for i,phase in enumerate((40,20,48,48,20,40,None)):
            if blocking_only and phase is not None:
                continue
            kind,kw=obs.options(cfg,p.name,'M4')
            gate=obs.make_filter(p,kind,v0,**kw)
            try:
                row=trial(name,phase,cfg,case,v0,g,c,p,gate,library,gpu,cache)
            finally:
                gate.close()
            row['summary']['archive_hits']=sum((row['scans'][int(a['source'][1:])]['key'],a['hash']) in cached for a in row['checks'])
            tag=name+'_'+str(i)
            write_json(out/(tag+'.json'),row)
            summary[tag]=row['summary']
    write_json(out/'nav.json',dict(rows=summary,sources=sources,logs={
        f.name:sha(f) for f in out.glob('*.json')}))


if __name__=='__main__':
    parser=ArgumentParser()
    for k in ('library','full','out'):
        parser.add_argument('--'+k,required=True,type=Path)
    parser.add_argument('--only',choices=obs.SELECTED)
    parser.add_argument('--archive',type=Path)
    parser.add_argument('--blocking-only',action='store_true')
    main(**vars(parser.parse_args()))
