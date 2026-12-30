"""Extra Q4 comparisons at similar compute time and below 10% pooled failures."""
from argparse import ArgumentParser
from contextlib import ExitStack
import ctypes as ct
from math import ceil
from pathlib import Path
from time import perf_counter

import numpy as np

from benchmarks.a13_timing import obs
from benchmarks.a14_capsule_bank import examples
from benchmarks.a14_cases import Resident, scene_inputs
from benchmarks.a14_length_interp import Bank, encode, read, score, segments
from benchmarks.a14_length_report import save
from benchmarks.a14_starts import pick
from benchmarks.a14_sweep import controller, prepare

TESTS = [('prev',64),('capsule',56),('prev',256),('capsule',96)]


def compare(src,bank,lib,path,case,factor):
    ref=read(path)
    prior=read(src/'paired/q4'/path.name)
    g,op,p,_,_=scene_inputs(case,(factor,1,1))
    L=p.units.length
    boxes=obs.scene(case)['w'].boxes
    sides=segments(boxes[ref['box']])
    xy=np.stack(np.meshgrid(*g.axes()[:2],indexing='ij'),-1).reshape(-1,2)*L
    planes=[((box.distance(xy)-p.footprint_radius)/L).reshape(op.shape[:2]).astype(np.float32)
            for box in boxes]
    now=np.min(planes,axis=0)
    rest=np.min([v for i,v in enumerate(planes) if i!=ref['box']],axis=0)
    full=ceil(40/(op.dt*p.units.time))
    m=bank.meta
    assert full==m['steps']
    e=.04/L
    origin=g.lo[:2]*L
    with ExitStack() as stack, controller(p) as gate:
        d,old=[Resident(lib,op,32) for _ in range(2)]
        for f,ell in ((d,now),(old,rest)):
            stack.callback(f.close)
            f.seed(ell)
            f.run(full-1,3)
            f.run(1,1)
        qs=[prepare(gate,g,dict(state=x[:-1],nominal=[0.]*p.model.n_control)) for x in ref['states']]
        ids,inv=np.unique(np.concatenate([q['indices'] for q in qs]),return_inverse=True)
        chunks=np.split(inv,np.cumsum([len(q['indices']) for q in qs])[:-1])
        def sample():
            nodes=np.concatenate([d.nodes(ids[j:j+2048]) for j in range(0,len(ids),2048)]).astype(float)
            return [q['w']@nodes[idx] for q,idx in zip(qs,chunks)]
        refs=[(h,pick(h,e)) for h in sample()]
        d.dll.reuse_field.restype=ct.c_char_p
        stats={}
        times={t:[] for t in TESTS}
        for rep in range(9):
            for arm,k in TESTS[rep%4:]+TESTS[:rep%4]:
                start=perf_counter()
                d.seed(now)
                if arm=='prev':
                    d.call('reuse_field',d.s,old.s)
                else:
                    bank.insert(d,old,encode(sides,origin,m['meters'],g.dx[-1],m['pitch'],m['count']))
                d.run(k,3)
                elapsed=1e3*(perf_counter()-start)
                if rep:
                    times[arm,k].append(elapsed)
                else:
                    s=score(sample(),refs,e)
                    if k!=56:
                        assert s==prior['arms'][arm+'_'+str(k)]
                    stats[arm,k]=s
        return [dict(case=path.stem,arm=a,k=k,**stats[a,k],median_ms=np.median(times[a,k]),
                     **{f'ms_{i}':t for i,t in enumerate(times[a,k])}) for a,k in TESTS]


if __name__=='__main__':
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('--src',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    lib=args.src/'capsule_fixed.so'
    bank=Bank(args.src/'q4',lib)
    try:
        rows=[r for fixture in examples('q4') for r in compare(args.src,bank,lib,*fixture)]
        assert len(rows)==64
        save(args.out,rows)
        for a,k in TESTS:
            v=[r for r in rows if r['arm']==a and r['k']==k]
            print(a,k,*(sum(x[t] for x in v) for t in ('critical','fails','blocked','extra','unsafe')),
                  np.percentile([x['median_ms'] for x in v],[50,95]))
    finally:
        bank.close()
