"""Cold M4/M7/M8 and chronological Previous/M9 controls, on archived A1.2 problems."""
from argparse import ArgumentParser
from contextlib import ExitStack
from copy import deepcopy
from pathlib import Path
from statistics import median
from time import perf_counter
import os
import subprocess
import numpy as np

from benchmarks.a12_native import read,obs
from benchmarks.a12_p0_compare import cases,audit
from benchmarks.a_theory_validation import sha,digest_array,write_json
from fast_brt.a12_frontier import FullFrontier
from fast_brt.a12_placement import Placement
from fast_brt.a12_regions import Regions
from fast_brt.certificate_reuse import CertificateOperator

ARMS = ('M4','M7','M8','Previous','M9','Delta','Packed')


def report(h):
    restart = np.flatnonzero((h[:,2]==3)|(h[:,2]==0))
    start = int(restart[0]) if len(restart) else len(h)
    return dict(first=int(h[0,0]), eval=int(h[:,0].sum()), changed=int(h[:,1].sum()),
                restricted=start if h[0,2] in (7,8) else 0, packed=int((h[:,2]==2).sum()),
                reactivated=int(h[start,1]) if 0<start<len(h) and h[0,2] in (7,8) else 0,
                history=digest_array(h))


def check(case,gate,g,c,w):
    ell,j,lo=case['ell'],case['j'],case['lower']
    d=audit.residual(c.op,w,ell,j)
    d.update(lower=float(abs(w-lo).max()),width=float(abs(j-lo).max()))
    assert max(d['width'],d['lower'],d['max_abs'])<=1e-8 and d['full']<=1e-10,d
    assert not any(d[k] for k in ('miss','extra','miss_closed','extra_closed','boundary','cap')),d
    for r in case['probes']:
        z=audit.motion.decision(gate,g,w,np.array(r['state']),np.array(r['nominal']))
        ref=r['decisions']['M0']
        assert (z['command'],z['failed'])==(ref['command'],ref['failed'])
    return dict(**d,probes=len(case['probes']))


def benchmark(args,name,prior):
    g,original,p,items=cases(args.run,name)
    _,_,v0=obs.worker_inputs(p.name,p.sensor.range)
    c=CertificateOperator(original.op,min(original.lower,min(0.,float(v0.data.min()))-v0.l_ref/2-1.))
    cfg=deepcopy(obs.load()['study'])
    cfg['safety']['unknown']='free'
    kind,kw=obs.options(cfg,p.name,'M4')
    results={}
    for case in items:
        case['faces']=audit.problem(case['meta'],None,p,v0,None,args.native)[2]
    with ExitStack() as stack:
        gate=obs.make_filter(p,kind,v0,**kw)
        stack.callback(gate.close)
        for rep in range(-1,args.reps):
            with ExitStack() as live:
                models,tables={},{}
                for arm in ARMS:
                    if arm in ('M4','Previous'):
                        session=FullFrontier(args.base,c,items[0]['ell'],policy='spatial')
                    else:
                        session=Regions(args.library,c,items[0]['ell'],
                            method={'M7':7,'M8':8,'M9':9,'Delta':10,'Packed':10}[arm],
                            pack=args.pack if arm=='Packed' else 0.)
                    models[arm]=live.enter_context(session)
                    if arm in ('M4','M7','M8','M9'):
                        tables[arm]=live.enter_context(Placement(session,g,v0))
                for idx,case in enumerate(items):
                    key=case['tag']
                    rec=results.setdefault(key,dict(kind=case['kind'],faces=len(case['faces']),arms={}))
                    order=(idx+rep)%len(ARMS)
                    batch={}
                    for arm in ARMS[order:]+ARMS[:order]:
                        session=models[arm]
                        t=perf_counter()
                        if arm=='M4':
                            tables[arm].place(case['faces'])
                        elif arm in tables:
                            session.place(tables[arm],case['faces'])
                        placed=perf_counter()
                        h,w,stats=session.update(case['plane'])
                        ms=1000*(perf_counter()-t)
                        batch[arm]=(w,h,stats,dict(ms=ms,place_ms=(placed-t)*1000,
                            **{k:v for k,v in stats.items() if k.endswith('_ms')}))
                    for arm,(w,h,stats,timing) in batch.items():
                        fingerprint=digest_array(w)
                        ref=prior[key]['arms']['M4' if arm in ('M4','M7','M8') else 'Previous']
                        same=fingerprint==ref['check']['hash']
                        if arm not in ('M7','M8'):
                            assert same and stats['sweeps']==ref['check']['sweeps'],(key,arm)
                        if rep<0:
                            assert stats['initial']['increase']==(case['kind']=='deletion')
                            checks=check(case,gate,g,c,w)
                            np.save(args.out/f'{key}_{arm}.npy',h)
                            rec['arms'][arm]=dict(hash=fingerprint,baseline_equal=same,
                                sweeps=len(h),check=checks,trials=[],**report(h))
                        else:
                            a=rec['arms'][arm]
                            assert a['hash']==fingerprint and a['history']==digest_array(h)
                            a['trials'].append(dict(position=list(batch).index(arm),**timing))
                            a['ms']=median(r['ms'] for r in a['trials'])
                    print(name,rep,key,[(a,round(t['ms'],2),len(h)) for a,(_,h,_,t) in batch.items()],flush=True)
    return results


def main(args):
    if not __debug__ or args.reps<1:
        raise ValueError('positive repetitions and assertions required')
    args.out.mkdir(exist_ok=False)
    prior=read(args.prior)['rows']
    sources={str(f):sha(f) for f in [args.library,args.base,args.prior,Path(__file__),
        Path('../fast-brt/fast_brt/a12_regions.py'),*args.library.parent.glob('*.cu')]}
    data={}
    for name in obs.SELECTED:
        if args.only and name!=args.only:
            continue
        r=benchmark(args,name,prior)
        write_json(args.out/(name+'.json'),r)
        data.update(r)
    write_json(args.out/'results.json',dict(rows=data,sources=sources,reps=args.reps,
        pack=args.pack,cpus=sorted(os.sched_getaffinity(0)),gpu=subprocess.check_output(
        ['nvidia-smi','--query-gpu=name,driver_version','--format=csv,noheader'],text=True).strip()))


if __name__=='__main__':
    ap=ArgumentParser()
    for k in ('run','native','prior','library','base','out'):
        ap.add_argument('--'+k,required=True,type=Path)
    ap.add_argument('--reps',type=int,default=len(ARMS))
    ap.add_argument('--pack',type=float,default=.005)
    ap.add_argument('--only',choices=obs.SELECTED)
    main(ap.parse_args())
