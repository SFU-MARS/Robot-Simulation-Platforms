"""Fixed 10 Hz scan / 20 Hz feedback. No wait or stale field on live control ticks."""
from argparse import ArgumentParser
from copy import deepcopy
from pathlib import Path
from statistics import median
from time import perf_counter

import numpy as np
from numba import get_num_threads, njit, prange
from benchmarks import a12_frontend as front

from benchmarks.a12_native import grid, obs, read
from benchmarks.a12_spatial_nav import pilot, Placement, CertificateOperator
from benchmarks.a12_m79 import Regions, write_json, sha
from fast_brt.a12_placement import terminal_start


@njit(cache=True, nogil=True, parallel=True)
def parallel_extend(level, xy, centers, half, radius):
    # Keep the serial center order inside each XY cell.
    for i in prange(level.shape[0]):
        front._extend(level[i:i+1], xy[i:i+1], centers, half, radius)


class RowLevel(front.FixedLevel):
    extend = staticmethod(parallel_extend)


class ParallelMotion(pilot.motion.Motion):
    def __init__(self, *args):
        super().__init__(*args)
        self.cache=RowLevel()


def simulate(case, p, g, c, cfg, gpu, v0, args, phase, cache):
    bound=min(c.lower,min(0.,float(v0.data.min()))-v0.l_ref/2-1.)
    numerical=CertificateOperator(c.op,bound)
    kind,kw=obs.options(cfg,p.name,'M4')
    gate=obs.make_filter(p,kind,v0,**kw)
    try:
        with Regions(args.library,numerical,np.zeros(c.op.shape),method=10,pack=args.pack) as s, \
                Placement(s,g,v0) as table:
            def run(prev,snap,sensor):
                t=perf_counter()
                if prev is None:
                    # No map access from the worker. Only initial placement needs faces.
                    faces=gate.scene(np.array(snap.state),sensor.occ).faces
                    if len(faces):
                        table.place(faces)
                    else:
                        terminal_start(s)
                h,w,stats=s.update(snap.plane)
                action='previous' if prev else ('M4' if len(faces) else 'E')
                return w,dict(**stats,action=action,wall=perf_counter()-t,evaluations=int(h[:,0].sum()))
            return pilot.drive(gpu,case,g,c,p,cfg,gate,'step',phase is not None,
                         phase_ms=40 if phase is None else phase,solver=run,audit_cache=cache,
                         sensor_type=ParallelMotion if args.parallel else pilot.motion.Motion,
                         prepare_motion=args.prepare_motion,precompute_hold=args.hold)
    finally:
        gate.close()


def verify(log,phase,old):
    for r in log['checks']:
        assert max(r['max_abs'],r['width'])<=1e-8 and r['full']<=1e-10
        assert all(r[k]==0 for k in ('boundary','cap','miss','extra','miss_closed','extra_closed'))
    for q in log['queries']:
        if phase is not None:
            assert q['backlog']<=2
            if q['status']=='available':
                assert q['age']<=.1 and q['response']<=.05
    jobs=[j for j in log['jobs'] if j.get('status')=='published' and j['stats']['action']=='previous']
    times=[j['latency_s']*1000 for j in jobs]
    hits=sum((log['scans'][int(r['source'][1:])]['key'],r['hash']) in old for r in log['checks'])
    available=[q for q in log['queries'] if q['status']=='available']
    log['summary'].update(phase=phase,archive_hits=hits,changes=len(jobs),
        initial=log['boot']['action'],max_ms=max(times,default=None),
        median_ms=median(times) if times else None,max_backlog=max(q.get('backlog',0) for q in log['queries']),
        age_ms=max((q['age']*1000 for q in available if 'age' in q),default=None),
        response_ms=max((q['response']*1000 for q in available if 'response' in q),default=None))


def main(args):
    if not __debug__:
        raise RuntimeError('enable assertions')
    args.out.mkdir(exist_ok=False)
    if args.hold and not args.prepare_motion:
        raise ValueError('hold requires prepare-motion')
    data=obs.load()
    cfg=deepcopy(data['study'])
    cfg['safety']['unknown']='free'
    gpu=pilot.methods.CudaJacobi(args.full)
    sources={str(f):sha(f) for f in (Path(__file__),Path(pilot.__file__),Path(front.__file__),args.library,args.full)}
    summary={}
    for name in obs.SELECTED:
        if args.only and name!=args.only:
            continue
        case=next(r for r in data['cases'] if r['id']==name)
        g,c,p,_=grid(name)
        _,_,v0=obs.worker_inputs(p.name,p.sensor.range)
        cache={}
        if args.archive:
            # Post-run numerical audits only. Never seed timing, field or controller.
            for f,digest in read(args.archive/'feedback.json')['logs'].items():
                if not Path(f).stem.startswith(name+'_'):
                    continue
                path=args.archive/f
                assert sha(path)==digest
                sources[f]=digest
                prior=read(path)
                for r in prior['checks']:
                    cache[prior['scans'][int(r['source'][1:])]['key'],r['hash']]=r
        old=set(cache)
        for i,phase in enumerate((40,args.phase,args.phase,40,None)):
            if args.live_only and phase is None:
                continue
            log=simulate(case,p,g,c,cfg,gpu,v0,args,phase,cache)
            verify(log,phase,old)
            tag=f'{name}_{i}'
            write_json(args.out/(tag+'.json'),log)
            summary[tag]=log['summary']
    write_json(args.out/'nav.json',dict(rows=summary,sources=sources,pack=args.pack,
        parallel=args.parallel,prepare_motion=args.prepare_motion,hold=args.hold,threads=get_num_threads(),
        logs={f.name:sha(f) for f in args.out.glob('*.json')}))


if __name__=='__main__':
    ap=ArgumentParser()
    for name in ('library','full','out'):
        ap.add_argument('--'+name,type=Path,required=True)
    ap.add_argument('--pack',type=float,default=0.)
    ap.add_argument('--archive',type=Path)
    ap.add_argument('--only',choices=obs.SELECTED)
    ap.add_argument('--parallel',action='store_true')
    ap.add_argument('--prepare-motion',action='store_true')
    ap.add_argument('--live-only',action='store_true')
    ap.add_argument('--hold',action='store_true')
    ap.add_argument('--phase',type=int,default=44,choices=range(50))
    main(ap.parse_args())
