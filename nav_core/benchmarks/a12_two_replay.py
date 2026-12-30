"""Compare two-step reuse with the chronological spatial reference at identical stopping steps."""
from argparse import ArgumentParser
from contextlib import ExitStack
from pathlib import Path
from statistics import median
from time import perf_counter

import numpy as np

from benchmarks.a12_m79 import cases, obs, sha, digest_array, read, write_json, FullFrontier, Regions
from fast_brt.certificate_reuse import CertificateOperator


def run(args):
    if not __debug__:
        raise ValueError('assertions required')
    args.out.mkdir(exist_ok=False)
    base=read(args.paired)['rows']
    arms={'Previous':None,'Two':0.,'TwoPacked':args.pack}
    result={}
    for name in obs.SELECTED:
        g,original,p,items=cases(args.run,name)
        _,_,v0=obs.worker_inputs(p.name,p.sensor.range)
        c=CertificateOperator(original.op,min(original.lower,min(0.,float(v0.data.min()))-v0.l_ref/2-1.))
        for rep in range(-1,3):
            with ExitStack() as stack:
                sessions={}
                for k,threshold in arms.items():
                    s=(FullFrontier(args.base,c,items[0]['ell'],policy='spatial') if threshold is None
                       else Regions(args.library,c,items[0]['ell'],method=10,pack=threshold))
                    sessions[k]=stack.enter_context(s)
                for idx,case in enumerate(items):
                    key=case['tag']
                    ref=base[key]['arms']['Previous']
                    rec=result.setdefault(key,dict(kind=case['kind'],arms={}))
                    offset=(rep+idx)%len(arms)
                    batch={}
                    for arm in list(arms)[offset:]+list(arms)[:offset]:
                        start=perf_counter()
                        h,w,stats=sessions[arm].update(case['plane'])
                        batch[arm]=(h,w,stats,(perf_counter()-start)*1000)
                    for k,(h,w,stats,ms) in batch.items():
                        assert digest_array(w)==ref['hash'] and len(h)==ref['sweeps'],(key,k,len(h),ref['sweeps'])
                        assert stats['final']['residual_F']==ref['check']['full']
                        if rep<0:
                            rec['arms'][k]=dict(hash=ref['hash'],history=digest_array(h),sweeps=len(h),
                                n=int(h[:,0].sum()),packed=int((h[:,2]==2).sum()),trials=[])
                            np.save(args.out/f'{key}_{k}.npy',h)
                        else:
                            a=rec['arms'][k]
                            assert digest_array(h)==a['history']
                            a['trials'].append(dict(ms=ms,solve_ms=stats['solve_ms'],position=list(batch).index(k)))
                            a['ms']=median(t['ms'] for t in a['trials'])
                    print(key,rep,[(k,round(b[-1],2),int(b[0][:,0].sum())) for k,b in batch.items()],flush=True)
        write_json(args.out/(name+'.json'),{k:v for k,v in result.items() if name in k})
    write_json(args.out/'two.json',dict(rows=result,arms=arms,
        sources={str(f):sha(f) for f in [Path(__file__),args.library,args.paired,args.base,
                                        *args.library.parent.glob('*.cu')]}))


if __name__=='__main__':
    ap=ArgumentParser()
    for flag in ('run','base','library','out','paired'):
        ap.add_argument('--'+flag,type=Path,required=True)
    ap.add_argument('--pack',type=float,default=.03)
    run(ap.parse_args())
